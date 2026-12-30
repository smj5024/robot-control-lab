"""从原代价和原闭环独立核验 MPC 求解、单项对照和复验隔离。"""

from __future__ import annotations

import json
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
import pytest

from harness import free_cases, free_stats, free_study, free_trials, mpc_trials
from harness.jitter_selection import design
from harness.stability_trials import END, WINDOW
from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC
from robot_control_lab.free_mpc import Horizon, LinearConfig, LinearMPC, ReleasedMPC


def test_original_trajectories() -> None:
    """无入参。六类同一初态下三条旧基线须逐拍一致，额外观察不改变原轨迹。"""
    _, params, cfg = free_study.inputs()
    for s in free_cases.plan("dev")[:6]:
        old = mpc_trials.compare(
            s, params={"a12": {}, "g13": {}, "m33": asdict(cfg)}, guard=design()["g13"]
        )
        for row, name in zip(old, ("lqr", "g13", "m33"), strict=True):
            trace = free_trials.run_one(s, name, cfg, params[name])["trace"]
            assert len(trace) == (END + WINDOW if s.group == "pulse" else END)
            for a, b in zip(row["trace"], trace[:END], strict=True):
                assert a["observation"] == b["x"]
                assert a["applied"][0] == b["force"]
                assert a["state_after"] == b["after"]


def test_release_keeps_modes() -> None:
    """无入参。复现贴近原反馈导致的限速冲突，并验证解除后仍在原区域跳过限速。"""
    _, _, cfg = free_study.inputs()
    base, a12 = mpc_trials.baseline()
    obs = AppliedEstimate(a12)
    original = CartMPC(base, obs, cfg)
    released = ReleasedMPC(base, obs, cfg)
    target = (0.0, 0.0)
    state = (0.0, 0.05, 0.0, 0.0)
    obs.prior = state
    obs.previous = 0.0
    old = original.act(state, target)[0]
    now = released.act(state, target)[0]
    assert original.soft_misses == 1 and released.soft_misses == 0
    assert old > 0 >= now and abs(now - base.act(state, target)[0]) > 0.30
    assert original.energy == released.energy
    # 原反馈已超过 0.8 N，m33 此时跳过限速；直接把 margin 改成零会误限速。
    state = (0.0, 0.05, 0.015, 0.0)
    obs.prior = state
    assert 0.8 < base.act(state, target)[0] < 1.5
    limit = np.full(3, 0.9)
    moves = released.plan.solve(np.array([*state, 0.0]), -limit, limit)
    assert released.act(state, target)[0] == pytest.approx(moves[0])
    assert released.active and released.soft_misses == 0 and moves[0] > 0.1
    obs.probability = 0.2
    assert released.act(state, target) == base.act(state, target)
    assert not released.active


def gradient(
    obs: AppliedEstimate,
    plan: Horizon,
    cfg: LinearConfig,
    initial: np.ndarray,
    commands: np.ndarray,
) -> np.ndarray:
    """按原状态逐拍正推、反推。由模型 obs、终值 plan、权重 cfg、初值 initial
    和整段推力 commands（N）返回原始目标对每一拍推力的导数。
    """
    states = [initial.copy()]
    for force in commands:
        future = obs.a @ states[-1][:4] + obs.b * force
        states.append(np.append(future, force))
    q = np.array([cfg.position, 0.1, 600.0, 0.01, 1.0])
    costate = 2 * plan.terminal @ states[-1]
    out = np.zeros(len(commands))
    for i in reversed(range(len(out))):
        # 车位和车速越限量的导数，加在每一步推进后的真实预测坐标上。
        xv = states[i + 1][:2]
        over = xv - np.clip(xv, [-0.02, -0.05], [0.02, 0.05])
        costate[:2] += 2 * over * [cfg.travel_cost, cfg.speed_cost]
        change = 2 * cfg.slew * (commands[i] - states[i][4])
        out[i] = costate[:4] @ obs.b + costate[4] + change
        costate = 2 * q * states[i] + np.append(obs.a.T @ costate[:4], -change)
    return out


@pytest.mark.parametrize("length", [6, 12, 24])
def test_optimality(length: int) -> None:
    """按规划长度 length（拍）核对每一拍的推力边界与原凸目标一阶最优条件。"""
    obs = AppliedEstimate(mpc_trials.baseline()[1])
    cfg = LinearConfig(length, 240, 1.0, 45, 400)
    plan = Horizon(obs.a, obs.b, cfg)
    for x, limited in (
        ([0.01, -0.04, 0.002, 0.0, 0.0], True),
        ([0.04, 0.08, 0.035, 0.12, -0.9], True),
        ([-0.10, 0.12, 0.24, 0.12, 0.0], False),
        ([0.06, -0.15, -0.19, -0.02, 0.5], False),
    ):
        state = np.array(x)
        u = plan.solve(state, limited)
        lo = np.full(length, -10.0)
        hi = -lo
        if limited:
            lo[0], hi[0] = state[4] - 0.9, state[4] + 0.9
        assert len(u) == length and np.all(u >= lo - 1e-8) and np.all(u <= hi + 1e-8)
        grad = gradient(obs, plan, cfg, state, u)
        np.testing.assert_allclose(np.clip(u - grad, lo, hi), u, rtol=0, atol=2e-5)
        np.testing.assert_allclose(plan.solve(-state, limited), -u, atol=1e-8)


def test_independent_controller() -> None:
    """无入参。独立方案在首拍和受扰期仍规划，限差只按上一拍实加力执行。"""
    obs = AppliedEstimate(mpc_trials.baseline()[1])
    ctrl = LinearMPC(obs, LinearConfig(12, 240, 1.0, 45, 400))
    x = (0.0, 0.0, 0.035, 0.12)
    target = (0.0, 0.0)
    assert ctrl.act(x, target)[0] > 1 and not ctrl.limited
    obs.previous = -0.9
    assert abs(ctrl.act(x, target)[0]) < 1e-7 and ctrl.limited
    obs.probability = 0.2
    assert ctrl.act(x, target)[0] > 1 and not ctrl.limited
    with pytest.raises(ValueError):
        ctrl.act(x, (0.0, 0.1))
    with pytest.raises(ValueError):
        LinearConfig(12, True, 1.0, 45, 400)
    with pytest.raises(ValueError):
        LinearConfig(6, 240, float("nan"), 45, 400)


def test_joint_gate() -> None:
    """无入参。不得靠抖动增加、牺牲恢复或遗漏失败回合换取联合目标。"""
    base = dict(
        success=20, hold=1, clean=10, failure=0, recovered=8, jitter=0.2, post=0.45
    )
    better = dict(base, success=21, hold=2)
    assert not free_stats.issues(better, base)
    for key, value in (
        ("failure", 1),
        ("clean", 9),
        ("success", 20),
        ("hold", 1),
        ("jitter", 0.201),
        ("post", None),
        ("recovered", 7),
    ):
        bad = dict(better, **{key: value})
        assert free_stats.issues(bad, base) == [key]
        assert free_stats.choose(dict(m33=base, h11=bad), ["h11"])["diagnostic"]
        assert (
            free_stats.choose(dict(m33=base, h11=bad, h12=better), ["h11", "h12"])[
                "selected"
            ]
            == "h12"
        )


def test_registration(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时目录 tmp_path 和替换器 monkeypatch 验证重复随机源与正式工况会被拒绝。"""
    s = free_cases.plan("dev")[0]
    trial = replace(s.trial, case=replace(s.trial.case, split="test"))
    _, _, cfg = free_study.inputs()
    with pytest.raises(ValueError):
        free_trials.run_one(replace(s, trial=trial), "lqr", cfg, {})
    spec = free_cases.settings()
    spec["dev"]["sensor"] = spec["validation"]["sensor"]
    copy = tmp_path / "cases.json"
    copy.write_text(json.dumps(spec), encoding="utf8")
    monkeypatch.setattr(free_cases, "SPEC", copy)
    with pytest.raises(ValueError):
        free_cases.settings()
    with pytest.raises(ValueError):
        free_study.run(
            tmp_path, split="validation", workers=1, verify=False, freeze=True
        )


def test_locked_selection(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在临时目录 tmp_path 用替换器 monkeypatch 验证开发选择和源码摘要不可偷换。"""
    files, params, _ = free_study.inputs()
    base = dict(
        success=20, hold=1, clean=10, failure=0, recovered=8, jitter=0.2, post=0.45
    )
    data = {k: base for k in params if k not in free_study.BASES[1:]}
    data["h22"] = dict(base, success=22, hold=3)
    info = free_study.selection(data, files, params)
    path = tmp_path / "selected.json"
    monkeypatch.setattr(free_study, "FREEZE", path)
    path.write_text(json.dumps(info), encoding="utf8")
    methods = free_study.locked(files, params)
    assert tuple(methods) == (*free_study.BASES, "h22")
    with pytest.raises(ValueError):
        free_study.locked(dict(files, other="changed"), params)
    info["selected"] = "h12"
    path.write_text(json.dumps(info), encoding="utf8")
    with pytest.raises(ValueError):
        free_study.locked(files, params)


def test_duration_and_scoring() -> None:
    """无入参。构造晚恢复、补时中断、提前越界的轨迹，检验原截止点和分母。"""
    sample = next(s for s in free_cases.plan("dev")[:6] if s.group == "pulse")
    _, params, cfg = free_study.inputs()
    trace = free_trials.run_one(sample, "h12", cfg, params["h12"])
    t = trace["trace"]
    assert len(t) == END + WINDOW and all(s["mpc"] for s in t)
    for j, s in enumerate(t):
        s["stable"] = j >= END - 8
        s["after"] = (0.0, 0.0, 0.0, 0.0) if s["stable"] else (0.04, 0.0, 0.0, 0.0)
    full = free_stats.measure(trace, t)
    assert full["hold45"] and full["success"] and full["ticks"] == 45
    t[END + 44].update(stable=False, after=(0.0, 0.051, 0.0, 0.0))
    interrupted = free_stats.measure(trace, t)
    assert interrupted["success"] and interrupted["ticks"] == 44
    assert interrupted["break"] == "v" and not interrupted["hold45"]
    t[2]["failed"] = True
    early = free_stats.measure(dict(trace, trace=t[:3]), t)
    assert early["failure"] and not early["recovered"] and early["post"] is None
