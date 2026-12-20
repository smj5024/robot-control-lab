"""核对新息实验的固定基准、因果顺序、预审和开发选优。"""

import json
from dataclasses import asdict
from pathlib import Path

import pytest

from harness import innovation_study as experiment
from harness import kalman_study as fixed
from harness.innovation_selection import design, improvements, select
from robot_control_lab.innovation import InnovationKalman


def test_common_input_and_fixed_methods() -> None:
    """无入参。逐拍核对旧基准，并从同一测量和上拍实加力独立计算估计。"""
    policy = experiment.fixed_lqr()
    _, q22 = experiment.inputs(policy)
    assert policy.gain == pytest.approx((-8.955110, -9.062318, -55.695530, -13.787849))
    registered = json.loads(fixed.FREEZE.read_bytes())
    assert asdict(q22) == registered["parameters"]["q22"]
    config = design(experiment.settings())["a22"]
    trial = experiment.plan("dev")[-1]
    tape, live = experiment.compare(
        trial, policy, {"kf": q22, "quiet": config.quiet(), "adaptive": config}
    )
    old_tape, old_live = fixed.compare(trial, policy, {"tuned": q22})
    for name, original in (("current", "current"), ("kf", "tuned")):
        assert live[name]["trace"] == old_live[original]["trace"]
        assert tape["estimates"][name] == old_tape["estimates"][original]

    observer = InnovationKalman(config)
    trace = live["adaptive"]["trace"]
    assert any(step["saturated"] for step in trace)
    for i in range(len(trace)):
        last = tape["applied"][i - 1] if i else None
        estimate = observer.update(tape["measurement"][i], last)
        assert estimate == tape["estimates"]["adaptive"][i]
    observer.reset()
    for i, step in enumerate(trace):
        last = trace[i - 1]["applied"] if i else None
        assert observer.update(step["measurement"], last) == step["observation"]
        assert step["shock_probability"] == observer.probability
        assert step["projected_z"] == observer.z


def test_trigger_window() -> None:
    """无入参。外力在动作后进入模型，首个受影响的测量位于下一拍。"""
    trace = [
        {"pulse": 30 <= i < 34, "shock_probability": float(i in (0, 30, 34))}
        for i in range(90)
    ]
    assert experiment.detection(trace, True) == (1, 4)
    assert experiment.detection(trace, False) == (2, 89)
    assert experiment.detection(trace[:10], True) == (0, 0)
    trace[31]["shock_probability"] = 0.5
    assert experiment.detection(trace, True) == (1, 4)


def test_stronger_baseline_per_goal() -> None:
    """无入参。两条基线分别占优时按每个指标较好者选优，失败优先。"""
    names = list(design(experiment.settings()))
    scores = {
        key: dict(
            theta_rad=0.02,
            omega_rad_s=0.04,
            success_rate=0.50,
            recovery_rate=0.7,
            points=80.0,
            failures=0,
            clean_misses=0,
        )
        for key in ["current", "kf", *names]
    }
    scores["current"]["recovery_rate"] = 0.8
    scores["kf"]["theta_rad"] = 0.01
    assert improvements(scores, "a11") == pytest.approx(
        dict(theta_rad=-1, omega_rad_s=0, recovery_rate=-0.125, success_rate=0)
    )
    scores["a12"].update(success_rate=0.8, failures=1)
    scores["a13"].update(success_rate=0.7, clean_misses=1)
    scores["a21"].update(recovery_rate=0.85)
    assert select(scores, names) == "a21"
    with pytest.raises(ValueError):
        select(scores, names[:-1])


def test_holdout_guard(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时目录 tmp_path 与 monkeypatch 隔离预审，确认拒绝后不运行工况。"""
    monkeypatch.setattr(experiment, "APPROVAL", tmp_path / "missing")
    monkeypatch.setattr(
        experiment, "plan", lambda *_: pytest.fail("未通过预审不能抽样")
    )
    with pytest.raises(ValueError, match="预审"):
        experiment.run(tmp_path / "invalid", holdout=True)
    assert not (tmp_path / "invalid").exists()


def test_frozen_version(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时副本 tmp_path 与 monkeypatch 验证源码、选优、q22 摘要均受保护。"""
    files, _ = experiment.inputs(experiment.fixed_lqr())
    data = json.loads(experiment.FREEZE.read_bytes())
    designs = design(experiment.settings())
    assert data["sources"] == files
    assert data["selected"] == select(data["dev"], list(designs))
    assert data["parameters"] == asdict(designs[data["selected"]])
    fake = tmp_path / "changed.json"
    fake.write_bytes(fixed.FREEZE.read_bytes() + b" ")
    monkeypatch.setattr(fixed, "FREEZE", fake)
    with pytest.raises(ValueError, match="q22"):
        experiment.inputs(experiment.fixed_lqr())
