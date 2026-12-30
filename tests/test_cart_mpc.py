"""倒立摆 MPC 的约束、最优性、观测时序及实验分组回归。"""

import json
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

from harness import mpc_cases as cases
from harness import mpc_study as lab
from harness.jitter_selection import design
from harness.mpc_stats import issues, select, summarize
from harness.mpc_trials import baseline, compare
from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from robot_control_lab.speed_guard import FeedbackEstimate


def controller() -> CartMPC:
    """无入参。返回与冻结反馈和观测器连接的局部 MPC。"""
    base, cfg = baseline()
    return CartMPC(base, AppliedEstimate(cfg), MPCConfig(6.0, 0.55, margin=0.32))


def test_cost_and_optimum() -> None:
    """无入参。直接逐拍积分核对凝聚代价，并检查约束解的一阶最优性。"""
    control = controller()
    obs, plan = control.observer, control.plan
    rng = np.random.default_rng(180)
    for i in range(60):
        initial = rng.normal(size=5) * [0.02, 0.05, 0.015, 0.06, 0.3]
        lo = -rng.uniform(0.05, 0.55, size=3)
        hi = rng.uniform(0.05, 0.55, size=3)
        if i % 3 == 0:
            lo[0] = hi[0]
        u = plan.solve(initial, lo, hi)
        assert np.all(u >= lo) and np.all(u <= hi)
        grad = plan.h @ u + plan.cross @ initial
        assert np.max(abs(u - np.clip(u - grad, lo, hi))) < 1e-8

        def cost(moves: np.ndarray, initial: np.ndarray) -> float:
            """输入力差 moves（N）和初值 initial，返回独立展开的 24 拍代价。"""
            x = initial[:4]
            force = initial[4]
            total = 0.0
            for t in range(24):
                old = force
                force = old + moves[t] if t < 3 else -np.dot(control.base.gain, x)
                x = obs.a @ x + obs.b * force
                z = x / [0.02, 0.05, np.pi / 180, np.pi / 36]
                total += z @ z + 6 * (force - old) ** 2
            return total

        expected = u @ plan.h @ u + 2 * u @ plan.cross @ initial
        assert cost(u, initial) - cost(np.zeros(3), initial) == pytest.approx(
            expected, abs=1e-7
        )
    with pytest.raises(ValueError):
        plan.solve(initial, np.ones(3), np.zeros(3))


@pytest.mark.parametrize("sign", [-1, 1])
def test_force_and_reset(sign: int) -> None:
    """以方向 sign 检查实加力、首拍、饱和后退让、冲击直通及复位，无返回。"""
    c = controller()
    obs = c.observer
    target = (0.0, 0.0)
    z = (0.0,) * 4
    state = (0.0, sign * 0.033, 0.0, 0.0)
    obs.update(z)
    assert c.act(state, target) == c.base.act(state, target)
    obs.update(z, (sign * 1.1,))
    obs.probability = 0.0
    force = c.act(state, target)[0]
    assert c.active and abs(force - sign * 1.1) <= 0.55 + 1e-12
    assert c.soft_misses == 1
    obs.previous = 0.0
    force = c.act(state, target)[0]
    v = obs.a[1] @ state + obs.b[1] * force
    assert abs(v) <= c.cfg.speed + 1e-12
    obs.probability = 0.1
    assert c.act(state, target) == c.base.act(state, target)
    assert not c.active
    obs.reset()
    c.reset()
    assert obs.previous is None and c.soft_misses == 0 and c.energy == 0


def test_same_estimation_and_applied_force() -> None:
    """无入参。用原滤波器从同一测量与实加力复算，检查每一拍和原 g13。"""
    sample = cases.plan("dev")[5]
    base, cfg = baseline()
    gain = tuple(base.gain)
    guard = design()["g13"]
    params = {"g13": {}, "m": asdict(controller().cfg)}
    g, m = compare(sample, params=params, guard=guard)
    before = lab.previous.controlled(sample, base, cfg, "g13", guard)
    assert g["metrics"] == before["metrics"]
    assert g["terminal"] == before["terminal"]
    obs = FeedbackEstimate(cfg)
    prev = None
    assert m["planned"] > 0
    for step in m["trace"]:
        assert step["observation"] == obs.update(step["measurement"], prev)
        if step["mpc"]:
            assert prev is not None
            assert abs(step["applied"][0] - prev[0]) <= 0.55 + 1e-12
        prev = step["applied"]
    assert tuple(base.gain) == gain


@pytest.mark.parametrize(
    "field", ["slew", "limit", "speed", "margin", "noisy", "switch_N"]
)
def test_bad_config(field: str) -> None:
    """把字段名 field 对应的参数改为非有限值，必须拒绝，无返回。"""
    with pytest.raises(ValueError):
        MPCConfig(**{"slew": 4.0, "limit": 0.6, field: float("nan")})


def test_fresh_groups(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时目录 tmp_path 与 monkeypatch 检查历史种子及跨批次重复，无返回。"""
    cfg = cases.settings()
    seeds = set()
    for key, count in cases.COUNTS.items():
        samples = cases.plan(key)
        assert len(samples) == 12 * count
        assert len({s.key for s in samples}) == len(samples)
        assert all(
            s.trial.case.split == ("test" if key == "holdout" else "dev")
            for s in samples
        )
        current = {s.trial.case.seed for s in samples}
        assert not seeds & current
        seeds.update(current)
        assert np.allclose(
            samples[0].trial.plant.state, np.negative(samples[6].trial.plant.state)
        )
    path = tmp_path / "spec.json"
    monkeypatch.setattr(cases, "SPEC", path)
    for seed in [5750600, 4750100, cfg["dev"]["initial"]]:
        cfg["replica"]["sensor"] = seed
        path.write_text(json.dumps(cfg))
        with pytest.raises(ValueError):
            cases.settings()


def test_selection_and_pairing() -> None:
    """无入参。核对镜像块分母、错配拒绝以及成功不能掩盖抖动或恢复退步。"""
    samples = cases.plan("dev")[:12]
    data: dict[str, list[dict]] = {"g13": [], "m11": []}
    for sample in samples:
        rows = compare(
            sample,
            params={"g13": {}, "m11": asdict(controller().cfg)},
            guard=design()["g13"],
        )
        for r in rows:
            data[r["controller_id"]].append(r)
    spec = {"pairs": 1, "bootstrap": 1024}
    result = summarize(data, samples, spec)
    cand, ref = result["m11"], result["g13"]
    diff = cand["all"]["recovered"] - ref["all"]["recovered"]
    assert cand["paired"]["effects"]["recovered"] == [diff / 2] * 3
    ref["all"].update(success=5, x_over=5, v_over=5, recovered=2)
    cand["all"] = dict(ref["all"], success=6, x_over=4, v_over=4)
    assert select(result) == "m11"
    for key, value in [("du_N", 1.0), ("recovered", 1), ("v_over", 5), ("x_over", 5)]:
        saved = cand["all"][key]
        cand["all"][key] = value
        assert key in issues(cand, ref)
        assert select(result) is None
        cand["all"][key] = saved
    data["m11"].reverse()
    with pytest.raises(ValueError):
        summarize(data, samples, spec)


def test_requires_review(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在 tmp_path 用 monkeypatch 隔离预审材料，确认正式组不能越过审核，无返回。"""
    monkeypatch.setattr(lab, "APPROVAL", tmp_path / "no.json")
    dev = {
        "all": dict(
            failure=0,
            success=5,
            recovered=1,
            x_over=4,
            v_over=3,
            du_N=0.2,
            theta_rad=0.001,
            omega_rad_s=0.01,
            points=60.0,
        ),
        "groups": {"clean": {"success": 2}},
    }
    path = tmp_path / "freeze.json"
    monkeypatch.setattr(lab, "FREEZE", path)
    params = {"g13": {}, "m21": {}}
    chosen = dict(dev, all=dict(dev["all"], success=6, x_over=3, v_over=2))
    frozen = dict(
        id="cart-mpc-v1",
        sources={},
        order=list(params),
        parameters=params,
        selected="m21",
        dev={"g13": dev, "m21": chosen},
    )
    path.write_text(json.dumps(frozen))
    assert lab.frozen({}, params, False) == ("m21", "")
    with pytest.raises(ValueError, match="预审"):
        lab.frozen({}, params, True)
    with pytest.raises(ValueError, match="冻结"):
        lab.frozen({"changed": "yes"}, params, False)
    frozen["selected"] = None
    frozen["dev"]["m21"] = dev
    path.write_text(json.dumps(frozen))
    assert lab.frozen({}, params, False) == ("m21", "")
    with pytest.raises(ValueError, match="没有符合全部条件的冻结候选"):
        lab.frozen({}, params, True)


def test_local_slew_is_not_global() -> None:
    """无入参。检查大偏差时允许原反馈扶杆，局部规划不会接管起摆。"""
    c = controller()
    c.observer.update((0.0,) * 4)
    c.observer.update((0.0,) * 4, (0.0,))
    state = (0.0, 0.0, 0.15, 0.0)
    force = c.act(state, (0.0, 0.0))
    assert force == c.base.act(state, (0.0, 0.0))
    assert abs(force[0]) > c.cfg.limit
    assert not c.active


def test_m33_switch_uses_observed_changes() -> None:
    """无入参。用相同当拍估计检查力差代价随测量修正强度切换，重置后不串扰。"""
    base, cfg = baseline()
    obs = AppliedEstimate(cfg)
    p = MPCConfig(**cases.settings()["rounds"][2]["m33"])
    control = CartMPC(base, obs, p)
    assert control.noisy is not None
    state = (0.005, 0.01, 0.001, 0.0)
    target = (0.0, 0.0)
    obs.previous = 0.02
    obs.prior = state
    quiet = control.act(state, target)
    assert control.energy == pytest.approx(0.0)
    # 取较大先验差，单拍平方差封顶 0.36，累积两拍才超过 0.207 N。
    obs.prior = (0.0, 0.0, -0.02, 0.0)
    assert control.act(state, target) == quiet
    assert control.energy < p.switch_N**2
    noisy = control.act(state, target)
    assert control.energy > p.switch_N**2
    assert abs(noisy[0] - 0.02) < abs(quiet[0] - 0.02)
    control.reset()
    assert control.act(state, target) == quiet
