"""对照冻结轨迹、通道消噪和分阶段滤波的因果性。"""

from __future__ import annotations

import json
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
import pytest

from harness import (
    mpc_trials,
    phase_audit,
    phase_cases,
    phase_probe,
    phase_study,
    phase_trials,
)
from harness.estimation_score import HOLD
from harness.jitter_selection import design
from harness.stability_trials import END, WINDOW
from robot_control_lab.cart_mpc import AppliedEstimate
from robot_control_lab.phase_kalman import PhaseConfig, PhaseEstimate


def test_frozen_reference() -> None:
    """无入参。与原始 m33 逐拍比较全部六组基准，加时不能改变控制和评分。"""
    _, _, cfg = phase_study.inputs()
    for sample in phase_cases.plan("dev")[:6]:
        old = mpc_trials.compare(
            sample, params={"m33": asdict(cfg)}, guard=design()["g13"]
        )[0]
        row = phase_trials.run_one(sample, "a12", cfg, {})
        values = phase_trials.metrics(row)
        assert values["success"] == (old["status"] == "success")
        assert values["jitter"] == pytest.approx(old["jitter"]["du_N"])
        assert values["theta_rmse"] == pytest.approx(old["jitter"]["theta_rad"])
        for s, t in zip(row["trace"][:END], old["trace"], strict=True):
            assert (s["x"], s["force"], s["after"]) == (
                t["observation"],
                t["applied"][0],
                t["state_after"],
            )
        if sample.group == "pulse":
            assert values["recovered"] == (old["metrics"]["recovery_s"] is not None)
            assert len(row["trace"]) == END + WINDOW


def test_noise_channels() -> None:
    """无入参。零噪声时移除任意通道的噪声都不能改变力或模式。"""
    _, _, cfg = phase_study.inputs()
    s = phase_cases.plan("probe")[0]
    trial = replace(s.trial, case=replace(s.trial.case, noise=0.0))
    sample = replace(s, trial=trial)
    result = phase_probe.one(sample, cfg)
    assert len(result["rows"]) == 90
    assert all(r["force"] == r["raw"] == 0 and not r["switch"] for r in result["rows"])
    trial = replace(s.trial, case=replace(s.trial.case, split="test"))
    with pytest.raises(ValueError):
        phase_probe.one(replace(s, trial=trial), cfg)


def test_identity() -> None:
    """无入参。单位倍率且不学习时输出、冲击概率和协方差均须等于原 a12。"""
    base = mpc_trials.baseline()[1]
    a = AppliedEstimate(base)
    b = PhaseEstimate(base, PhaseConfig(1.0))
    rng = np.random.default_rng(152)
    for i in range(48):
        y = tuple(rng.normal(0, 0.03, 4))
        u = None if i == 0 else (float(rng.normal()),)
        assert a.update(y, u) == b.update(y, u)
        assert a.probability == b.probability
        np.testing.assert_array_equal(a.covariance, b.covariance)


def test_reset_and_shock() -> None:
    """无入参。平稳期按历史改方差，强冲击即时退出，重置后清除历史。"""
    opts = PhaseConfig(0.1, 0.06)
    obs = PhaseEstimate(mpc_trials.baseline()[1], opts)
    y = (0.0,) * 4
    obs.update(y)
    for _ in range(opts.dwell + 1):
        obs.update(y, (0.0,))
    assert obs.scale < 1
    np.testing.assert_allclose(obs._q, obs._nominal_q * opts.quiet)
    shock = tuple(3 * obs.b)
    obs.update(shock, (0.0,))
    assert obs.calm == 0 and obs.probability > 0.9
    obs.update(y, (0.0,))
    np.testing.assert_allclose(obs._q, obs._nominal_q * opts.shock)
    assert np.linalg.eigvalsh(obs.covariance).min() >= -1e-12
    obs.reset()
    assert obs.calm == 0 and obs.scale == 1.0 and obs.previous is None
    np.testing.assert_array_equal(obs.covariance, obs._nominal_r)


def test_isolation(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时目录 tmp_path 和替换器 monkeypatch 核验种子冲突及冻结改动被拒绝。"""
    data = phase_cases.settings()
    data["validation"]["sensor"] = data["dev"]["sensor"]
    path = tmp_path / "bad.json"
    path.write_text(json.dumps(data), encoding="utf8")
    monkeypatch.setattr(phase_cases, "SPEC", path)
    with pytest.raises(ValueError):
        phase_cases.settings()
    monkeypatch.setattr(phase_study, "FREEZE", path)
    saved = dict(
        id="cart-phase-kf-v1",
        sources={"old": "a"},
        order=["k11"],
        parameters={"a12": {}, "k11": {}},
        ranks={"k11": [True]},
        selected="k11",
    )
    path.write_text(json.dumps(saved), encoding="utf8")
    with pytest.raises(ValueError):
        phase_study.locked({"old": "b"}, saved["parameters"])


def test_last_hold() -> None:
    """无入参。第 90 拍才恢复可以通过原规则，额外 45 拍最后一拍越线仍算保持失败。"""
    s = dict(
        stable=True,
        failed=False,
        after=(0.0,) * 4,
        delta=0.0,
        force=0.0,
        mpc=False,
        x=(0.0,) * 4,
        truth=(0.0,) * 4,
    )
    bad = s | dict(stable=False, after=(0.03, 0.0, 0.0, 0.0))
    trace = [bad] * (END - HOLD) + [s] * (HOLD + WINDOW - 1) + [bad]
    data = phase_trials.metrics(dict(trace=trace, group="pulse"))
    assert data["success"] == data["sustained"] == 1
    assert data["ticks"] == 44 and data["hold45"] == 0


def test_persistent_force() -> None:
    """无入参。连续大力时利用历史，力撤掉时清空记忆；不读取施加外力的起止标记。"""
    base = mpc_trials.baseline()[1]
    active = PhaseEstimate(base, PhaseConfig(1.0, walk=0.12))
    original = AppliedEstimate(base)
    truth = np.zeros(4)
    for obs in (active, original):
        obs.update(tuple(truth))
    for i, force in enumerate((2.5, 2.5, 2.5, 0.0, 0.0)):
        truth = active.a @ truth + active.b * force
        y = tuple(truth)
        reference = original.update(y, (0.0,))
        value = active.update(y, (0.0,))
        if i == 0:
            assert value == reference
        if i == 1:
            assert active.load is not None and value != reference
        if i == 4:
            assert active.load is None
        assert np.linalg.eigvalsh(active.covariance).min() >= -1e-12


def test_model_prediction() -> None:
    """无入参。非线性均值使用上拍实加力，不能改动 m33 用的 A、B 矩阵。"""
    from robot_control_lab.cart_filters import _predict_ekf

    base = mpc_trials.baseline()[1]
    filt = PhaseEstimate(base, PhaseConfig(0.4, model=0.07, nonlinear=True))
    x = (0.02, 0.03, 0.13, 0.11)
    filt.update(x)
    a, b = filt.a.copy(), filt.b.copy()
    expected, _ = _predict_ekf(x, 2.1)
    value = filt.update(tuple(expected), (2.1,))
    np.testing.assert_allclose(value, expected, atol=1e-13)
    np.testing.assert_array_equal(filt.a, a)
    np.testing.assert_array_equal(filt.b, b)
    assert filt.previous == 2.1


def test_freeze_priority() -> None:
    """无入参。外力恢复下降或补时越界的候选不能靠总成功数挤掉联合达标者。"""

    def score(success: int, recovery: int, hold: int, failure: int = 0) -> dict:
        """输入成功、恢复、保持与失败数四个整数，返回选优测试字典。"""
        return {
            "all": dict(success=success, failure=0, extra_failure=failure, jitter=0.2),
            "groups": {
                "pulse": dict(recovered=recovery, hold45=hold, sustained=2),
                "clean": dict(success=1),
            },
        }

    results = {
        "a12": score(5, 4, 1),
        "k11": score(7, 3, 4),
        "k12": score(6, 4, 2),
        "k13": score(8, 5, 5, 1),
    }
    saved = phase_study.selection(results, {}, dict.fromkeys(results))
    assert saved["selected"] == "k12"


@pytest.mark.parametrize(
    "bad",
    [
        {"walk": -1},
        {"learn": 0.4},
        {"dwell": 0},
        {"model": float("nan")},
        {"nonlinear": 1},
    ],
)
def test_invalid(bad: dict) -> None:
    """由非法参数字典 bad 测试协方差、拍数及开关的边界检查。"""
    with pytest.raises(ValueError):
        PhaseConfig(0.1, **bad)


def test_common_and_periods() -> None:
    """无入参。核对震后同拍分母、最后一拍越线和测量到达时刻。"""
    good = dict(stable=True, x=(0.0,) * 4, truth=(0.0,) * 4, delta=0.0)
    bad = good | dict(stable=False)
    trace = [bad] * 34 + [good] * (END + WINDOW - 34)
    trace[31] = bad | dict(delta=2.0)
    assert phase_audit.periods(trace, "pulse")["shock"][2] == 1.0
    assert phase_audit.periods(trace, "pulse")["return"][2] == 0.0
    other = trace.copy()
    other[34] = bad
    other[43 + 44] = bad
    assert phase_audit.common(trace, other) == (1, 0)
    assert phase_audit.common(trace, [bad] * END) is None
