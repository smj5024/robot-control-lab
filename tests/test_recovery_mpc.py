"""验证受扰记忆、恢复预算、约束、冻结对照和配对分母。"""

import json
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

from harness import mpc_trials, recovery_cases, recovery_study
from harness.jitter_selection import design
from harness.recovery_stats import issues, select, summarize
from harness.recovery_trials import compare
from robot_control_lab.cart_mpc import AppliedEstimate, MPCConfig
from robot_control_lab.recovery_mpc import RecoveryConfig, RecoveryMPC
from robot_control_lab.speed_guard import FeedbackEstimate

TARGET = (0.0, 0.0)
ZERO = (0.0,) * 4


def nominal() -> dict:
    """无入参。读取上轮冻结的 m33 参数字典。"""
    freeze = recovery_cases.ROOT / "configs/mpc-selected.json"
    return json.loads(freeze.read_bytes())["parameters"]["m33"]


def make(horizon: int = 8) -> RecoveryMPC:
    """按上限 horizon（拍）构造需连续两拍冲击的控制器并返回。"""
    policy, cfg = mpc_trials.baseline()
    obs = AppliedEstimate(cfg)
    obs.prior = ZERO
    obs.previous = 0.0
    return RecoveryMPC(
        policy, obs, MPCConfig(**nominal()), RecoveryConfig(3, 3, 4, horizon, 2)
    )


@pytest.mark.parametrize(
    "field,value",
    [
        ("confirm", 0),
        ("horizon", False),
        ("drift_mm", float("nan")),
        ("velocity", 0),
        ("rest_slew", float("inf")),
        ("quiet_slew", -1),
    ],
)
def test_limits(field: str, value: float) -> None:
    """将配置项 field 设为非法值 value，要求拒绝，测试无返回。"""
    with pytest.raises(ValueError):
        RecoveryConfig(
            **{"position": 2, "velocity": 2, "slew": 6, "horizon": 6, field: value}
        )


def test_hysteresis_and_lqr_gap() -> None:
    """无入参。冲击需确认，强扰时直通，LQR 扶杆期间保留回中预算。"""
    c = make()
    obs = c.observer
    z = (0.025, 0.0, 0.0, 0.0)
    for p in (0.5, 0.05, 0.04):
        obs.probability = p
        c.act(z, TARGET)
    assert c.phase == "settle" and c.remaining == 0
    for p in (0.5, 0.9, 0.1):
        obs.probability = p
        assert c.act(z, TARGET) == c.base.act(z, TARGET)
        assert c.phase == "lqr"
    obs.probability = 0.09
    c.act(z, TARGET)
    assert c.phase == "settle" and c.remaining == 8
    for _ in range(10):
        c.act((0.11, 0.0, 0.0, 0.0), TARGET)
        assert c.phase == "lqr" and c.remaining == 8
    for i in range(8):
        c.act(z, TARGET)
        assert c.phase == "recover" and c.remaining == 7 - i
    c.act(z, TARGET)
    assert c.phase == "settle"


def test_repeated_shocks_quiet_exit_and_reset() -> None:
    """无入参。测试强噪声档覆盖、再次冲击、稳定三拍退出和跨回合复位。"""
    c = make()
    for _ in range(2):
        for p in (1.0, 1.0, 0.0, 0.0):
            c.observer.probability = p
            c.energy = 1.0
            c.act(ZERO, TARGET)
        assert c.remaining == 7 and c.phase == "recover"
        assert c.noisy is c.return_plan and c.energy < 1
    c.act(ZERO, TARGET)
    c.act(ZERO, TARGET)
    assert c.inside == 3 and c.remaining == 0
    c.act(ZERO, TARGET)
    assert c.phase == "settle" and c.noisy is not c.return_plan
    c.reset()
    assert c.energy == c.inside == c.quiet == c.remaining == c.shocks == 0


def test_same_measurements_and_guards() -> None:
    """无入参。对照原实验逐拍结果，独立复算滤波和真实力差，确认闭环因果性。"""
    sample = recovery_cases.plan("dev")[5]
    base, cfg = mpc_trials.baseline()
    gains = tuple(base.gain)
    guard = design()["g13"]
    params = {"g13": {}, "m33": nominal()}
    older = mpc_trials.compare(sample, params=params, guard=guard)
    p = RecoveryConfig(3.0, 3.0, 4.0, 22, 2)
    rows = compare(sample, params=params | {"r": asdict(p)}, guard=guard)
    assert all(
        old["trace"] == new["trace"] for old, new in zip(older, rows[:2], strict=True)
    )
    observer = FeedbackEstimate(cfg)
    prev = None
    trial = rows[-1]
    assert trial["recover_steps"] > 0 and trial["shock_seen"]
    for step in trial["trace"]:
        assert step["observation"] == observer.update(step["measurement"], prev)
        if step["mpc"]:
            assert prev is not None
            assert abs(step["applied"][0] - prev[0]) <= 0.9 + 1e-10
        prev = step["applied"]
    assert gains == tuple(base.gain)
    u = np.array([s["applied"][0] for s in trial["trace"]])
    assert trial["post_du"] == pytest.approx(np.sqrt(np.mean(np.diff(u)[33:] ** 2)))


def test_no_shock_reproduces_m33() -> None:
    """无入参。相同稳态配置且没有冲击时必须逐拍重现旧控制器。"""
    params = {"m33": nominal(), "r": asdict(RecoveryConfig(3, 3, 4, 22, 2))}
    sample = recovery_cases.plan("dev")[0]
    _, m, r = compare(sample, params=params, guard=design()["g13"])
    assert not r["recover_steps"]
    assert [x["applied"] for x in r["trace"]] == [x["applied"] for x in m["trace"]]


def test_different_windows(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用 tmp_path 临时目录和 monkeypatch 核查三批隔离和历史种子冲突，无返回。"""
    cfg = recovery_cases.settings()
    used: set[int] = set()
    for batch, count in recovery_cases.COUNTS.items():
        rows = recovery_cases.plan(batch)
        assert len(rows) == 12 * count == len({s.key for s in rows})
        seeds = {s.trial.case.seed for s in rows}
        assert not used & seeds
        used.update(seeds)
        assert set(s.trial.case.split for s in rows) == {
            "test" if batch == "holdout" else "dev"
        }
    path = tmp_path / "new.json"
    monkeypatch.setattr(recovery_cases, "SPEC", path)
    for seed in (6750100, 6750531, 6751200, 9638033, cfg["replica"]["bootstrap"]):
        cfg["dev"]["sensor"] = seed
        path.write_text(json.dumps(cfg))
        with pytest.raises(ValueError):
            recovery_cases.settings()


def test_paired_effects() -> None:
    """无入参。用同一镜像块核对独立分母、基线标签、区间方向与错配拒绝。"""
    samples = recovery_cases.plan("dev")[:12]
    params = {"g13": {}, "m33": nominal(), "r": asdict(RecoveryConfig(2, 2, 10, 20))}
    data: dict[str, list[dict]] = {k: [] for k in params}
    for s in samples:
        for row in compare(s, params=params, guard=design()["g13"]):
            data[row["controller_id"]].append(row)
    spec = {"pairs": 1, "bootstrap": 102}
    for key in ("g13", "m33", "r"):
        for i in (5, 11):
            data[key][i]["metrics"]["recovery_s"] = None
    data["m33"][5]["metrics"]["recovery_s"] = 1.0
    for i in (5, 11):
        data["r"][i]["metrics"]["recovery_s"] = 2.0
    result = summarize(data, samples, spec)
    for key, rate in (("g13", 1.0), ("m33", 0.5)):
        delta = result["r"]["paired"][key]
        assert delta["relative_to"] == key
        assert delta["effects"]["recovered"] == [rate] * 3
    assert result["r"]["paired"]["m33"]["pulse"]["common_time_delta_s"] == 1.0
    data["m33"].reverse()
    with pytest.raises(ValueError):
        summarize(data, samples, spec)


def test_selection_and_review(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用 tmp_path 和 monkeypatch 构造双基准与缺失预审，检查未达标不能冒充通过。"""
    ref = dict(
        success=5,
        recovered=2,
        x_over=4,
        v_over=3,
        du_N=0.2,
        failure=0,
        points=51,
        theta_rad=0.01,
        omega_rad_s=0.02,
    )
    g = {"all": ref, "groups": {"clean": {"success": 1}}}
    m = dict(g, all=dict(ref, du_N=0.18))
    ok = dict(m, all=dict(m["all"], success=6, recovered=3, x_over=3))
    regressed = dict(m, all=dict(ok["all"], success=7, du_N=0.19))
    assert not issues(regressed, g)
    assert issues(regressed, m) == ["du_N"]
    data = {"g13": g, "m33": m, "r11": regressed, "r12": ok}
    assert select(data) == "r12"
    path = tmp_path / "frozen.json"
    params = {k: {} for k in data}
    frozen = dict(
        id="cart-recovery-v1",
        dev=data,
        selected="r12",
        parameters=params,
        order=list(params),
        sources={},
    )
    path.write_text(json.dumps(frozen))
    monkeypatch.setattr(recovery_study, "FREEZE", path)
    monkeypatch.setattr(recovery_study, "APPROVAL", tmp_path / "unreviewed")
    with pytest.raises(ValueError, match="预审"):
        recovery_study.frozen({}, params, True)
    with pytest.raises(ValueError, match="冻结"):
        recovery_study.frozen({"changed": "x"}, params, False)
