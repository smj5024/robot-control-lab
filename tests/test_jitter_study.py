"""检验固定反馈、预测速度修正、开发选优和独立评测隔离。"""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

from harness import innovation_study as previous
from harness import jitter_study as lab
from harness.jitter_selection import design, issues, select
from robot_control_lab.innovation import InnovationKalman
from robot_control_lab.speed_guard import FeedbackEstimate, GuardConfig, SpeedGuard


def pair(config: GuardConfig) -> tuple[FeedbackEstimate, SpeedGuard]:
    """按给定配置 config 返回同一回合的观测器和推力修正器。"""
    policy = lab.fixed_lqr()
    obs = FeedbackEstimate(lab.inputs(policy)[2])
    return obs, SpeedGuard(policy, obs, config)


@pytest.mark.parametrize("side", [-1, 1])
def test_projection(side: int) -> None:
    """检查左右方向 side 下，速度保护只在所需修正不大时投影到软限值。"""
    obs, guard = pair(GuardConfig(0.0, 0.045, 0.32))
    target = (0.0, 0.0)
    state = (0.0, side * 0.033, 0.0, 0.0)
    assert guard.act(state, target) == guard.base.act(state, target)
    obs.prior = state
    (force,) = guard.act(state, target)
    projected = obs.a @ state + obs.b * force
    assert projected[1] == pytest.approx(side * 0.045)
    assert abs(force) < abs(guard.base.act(state, target)[0])
    obs.probability = 0.1
    assert guard.act(state, target) == guard.base.act(state, target)
    obs.probability = 0.0
    fast = (0.0, side * 0.05, 0.0, 0.0)
    assert guard.act(fast, target) == guard.base.act(fast, target)
    obs.reset()
    assert obs.prior is None


def test_preview_and_innovation() -> None:
    """无入参。独立核对削弱新息引起的推力和多步模型预测退让。"""
    obs, guard = pair(design()["g11"])
    obs.prior = (0.001, 0.0, -0.001, 0.0)
    state = (0.0, 0.0, 0.002, 0.0)
    target = (0.0, 0.0)
    raw = guard.base.act(state, target)[0]
    correction = -np.dot(guard.base.gain, np.subtract(state, obs.prior))
    assert guard.act(state, target)[0] == pytest.approx(raw - 0.15 * correction)
    assert guard._room((0.0,) * 4, 0.0, target)
    assert not guard._room((0.0, 0.0, 0.017, 0.05), 0.0, target)
    with pytest.raises(ValueError):
        GuardConfig(0.5, float("nan"), 0.4)


def test_actual_force_and_causality() -> None:
    """无入参。独立递推每拍 a12，检查预测取上次实加力，保留原 K 和三条基准。"""
    policy = lab.fixed_lqr()
    _, q22, a12 = lab.inputs(policy)
    sample = lab.plan("dev")[-1]
    methods: dict[str, previous.Parameters] = {"kf": q22, "adaptive": a12}
    original, reference = previous.compare(sample, policy, methods)
    limits = {"g13": design()["g13"], "g32": design()["g32"]}
    tape, rows = lab.compare(sample, policy, q22, a12, limits)
    for name, row in reference.items():
        assert row["trace"] == rows[name]["trace"]
        assert tape["estimates"][name] == original["estimates"][name]
    assert policy.gain == pytest.approx((-8.955110, -9.062318, -55.695530, -13.787849))
    for name in limits:
        assert tape["estimates"][name] == original["estimates"]["adaptive"]
        observer = InnovationKalman(a12)
        applied = None
        changed = 0
        for step in rows[name]["trace"]:
            x = observer.update(step["measurement"], applied)
            assert x == step["observation"]
            u = -np.dot(policy.gain, x)
            assert step["raw_lqr_N"] == pytest.approx(u)
            (command,) = step["requested"]
            if abs(u - command) > 1e-9:
                changed += 1
                assert observer.probability < 0.1
            applied = step["applied"]
            assert applied[0] == min(10, max(-10, command))
        assert changed > 0


def example() -> dict:
    """无入参。返回一份有九个合格候选的合成开发计数表。"""
    base = dict(
        failure=0,
        clean=64,
        success=160,
        recovered=40,
        theta_rad=0.002,
        omega_rad_s=0.01,
        speed_m_s=0.04,
        du_N=0.3,
        over=190,
        points=48.0,
    )
    data = {k: base.copy() for k in ("adaptive", "current", "kf")}
    for name in design():
        data[name] = dict(base, success=165, over=170, du_N=0.27)
    return data


def test_reject_tradeoffs() -> None:
    """无入参。成功较多也不得以恢复率、估计精度或过高车速波动换取。"""
    data = example()
    candidate = data["g11"]
    candidate.update(success=250, recovered=39)
    assert select(data, list(design())) == "g12"
    for field in ("theta_rad", "omega_rad_s", "speed_m_s", "du_N"):
        item = dict(data["g12"], **{field: data["adaptive"][field] * 1.06})
        assert issues(item, data["adaptive"])
    for row in data.values():
        row["success"] = 160
    with pytest.raises(ValueError, match="成功数"):
        select(data, list(design()))


def test_holdout_guard(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时路径 tmp_path 与替换工具 monkeypatch 阻断未预审及篡改冻结的请求。"""
    proof = tmp_path / "approval.json"
    frozen = tmp_path / "selection.json"
    monkeypatch.setattr(lab, "ROOT", tmp_path)
    monkeypatch.setattr(lab, "FREEZE", frozen)
    monkeypatch.setattr(lab, "APPROVAL", proof)
    with pytest.raises(ValueError, match="独立预审"):
        lab.approved({}, lab.settings())

    data = example()
    record = {
        "id": lab.settings()["id"],
        "sources": {},
        "parameters": {k: asdict(v) for k, v in design().items()},
        "selected": "g12",
        "dev": data,
    }
    frozen.write_text(json.dumps(record), encoding="utf8")
    proof.write_text("{}", encoding="utf8")
    with pytest.raises(ValueError, match="预审"):
        lab.approved({}, lab.settings())
    monkeypatch.setattr(lab, "authorize", lambda *_: "test")
    with pytest.raises(ValueError, match="选优"):
        lab.approved({}, lab.settings())
