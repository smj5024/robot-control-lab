"""检验渐进制动、冲击时序、基准一致性和首次回稳后持续率。"""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from harness import brake_cases, brake_study, mpc_trials, recovery_trials
from harness.brake_stats import _effect, _hold, issues, select
from harness.brake_trials import _diagnose, _prefix, compare
from harness.jitter_selection import design
from robot_control_lab.brake_mpc import LEVELS, BrakeConfig, BrakeMPC
from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from robot_control_lab.speed_guard import FeedbackEstimate

ZERO = (0.0,) * 4
TARGET = (0.0, 0.0)
OFFSET = (0.03, 0.0, 0.0, 0.0)


def _params() -> dict:
    """无入参。返回三条冻结基准和一个开发候选的参数字典。"""
    path = brake_cases.ROOT / "configs/recovery-selected.json"
    data = json.loads(path.read_bytes())["parameters"]
    return {k: data[k] for k in ("g13", "m33", "r22")} | {
        "b12": brake_cases.settings()["rounds"][0]["b12"]
    }


def _make() -> BrakeMPC:
    """无入参。构造一个带上拍实加力、可控制新息的回中 MPC。"""
    base, a12 = mpc_trials.baseline()
    obs = AppliedEstimate(a12)
    obs.previous = 0.0
    obs.prior = ZERO
    params = _params()
    return BrakeMPC(base, obs, MPCConfig(**params["m33"]), BrakeConfig(**params["b12"]))


@pytest.mark.parametrize(
    "key,value",
    [
        ("position", True),
        ("velocity", False),
        ("near_velocity", 1),
        ("near_slew", float("nan")),
        ("radius_mm", 10),
        ("dwell", True),
        ("horizon", 0),
        ("horizon", float("inf")),
        ("slew", 201),
    ],
)
def test_invalid(key: str, value: float) -> None:
    """将配置名 key 设为非法值 value，要求拒绝而非进入闭环，无返回。"""
    with pytest.raises(ValueError):
        replace(_make().brake, **{key: value})


def _feed(c: BrakeMPC, signs: tuple[int, ...]) -> None:
    """向控制器 c 顺序送入高概率新息符号 signs，零代表平静，不返回数据。"""
    for sign in signs:
        c.observer.probability = 0.98 if sign else 0.05
        c.observer.z = 8.0 * sign
        c.act(OFFSET, TARGET)


def test_first_swing_and_reversal() -> None:
    """无入参。防止初始扶杆和反向噪声触发，并检查再次受扰及时复位。"""
    c = _make()
    _feed(c, (1, 1, 1, 0, 0))
    assert c.phase == "settle" and c.remaining == 0
    _feed(c, (-1, -1, 1, 0, 0))
    assert c.remaining == 0
    _feed(c, (1, 1, 1, 0))
    assert c.phase == "settle" and c.remaining == c.brake.horizon
    c.act((0.2, 0.0, 0.0, 0.0), TARGET)
    assert c.phase == "lqr" and c.remaining == c.brake.horizon
    _feed(c, (0,))
    assert c.phase == "recover" and c.remaining == c.brake.horizon - 1
    _feed(c, (-1, -1, -1))
    assert c.remaining == c.brake.horizon and c.level == 0
    c.reset()
    assert c.streak == c.remaining == c.quiet == c.inside == c.level == 0


def test_gradual_brake_and_exact_return() -> None:
    """无入参。制动有界单调，离开回中后用相同输入重现 m33 两个噪声档。"""
    c = _make()
    original = c.plan, c.noisy
    _feed(c, (0, 1, 1, 1, 0))
    assert c._next_level(0.037, -0.12) > c._next_level(0.037, 0.12)
    levels = []
    for _ in range(c.brake.dwell):
        c.act(ZERO, TARGET)
        levels.append(c.level)
        assert c.phase == "recover" and (c.plan, c.noisy) == original
    assert levels[:4] == [2, 4, 6, LEVELS] and c.remaining == 0
    for energy in (0.0, 1.0):
        m = CartMPC(c.base, c.observer, c.cfg)
        m.energy = c.energy = energy
        assert c.act(OFFSET, TARGET) == m.act(OFFSET, TARGET)
        assert c.phase == "settle" and c.energy == m.energy


def test_recovery_budget_and_reset() -> None:
    """无入参。远离中心时预算到期，下一拍恢复原控制。"""
    c = _make()
    _feed(c, (0, 1, 1, 1, 0))
    for _ in range(c.brake.horizon):
        c.act(OFFSET, TARGET)
        assert c.phase == "recover"
    c.act(OFFSET, TARGET)
    assert c.phase == "settle" and c.remaining == 0


def test_four_policies_and_prefix() -> None:
    """无入参。核对三基准轨迹、滤波时序、力差约束和从未受扰时的完全等价。"""
    params = _params()
    guard = design()["g13"]
    samples = brake_cases.plan("dev")
    policy, a12 = mpc_trials.baseline()
    gains = tuple(policy.gain)
    for idx in (0, 3, 4, 5):
        sample = samples[idx]
        old = recovery_trials.compare(
            sample, params={k: v for k, v in params.items() if k != "b12"}, guard=guard
        )
        rows = compare(sample, params=params, guard=guard)
        for ref, row in zip(old, rows[:3], strict=True):
            assert ref["trace"] == row["trace"]
        b = rows[-1]
        assert not b["premature"]
        assert (b["entered"] is not None) == (idx == 5)
        obs = FeedbackEstimate(a12)
        prev = None
        for s in b["trace"]:
            assert s["observation"] == obs.update(s["measurement"], prev)
            if s["mpc"]:
                assert prev and abs(s["applied"][0] - prev[0]) <= 0.9 + 1e-10
            prev = s["applied"]
        b["trace"][0]["requested"] = (999.0,)
        with pytest.raises(ValueError, match="偏离 m33"):
            _prefix(b, rows[1])
    assert tuple(policy.gain) == gains


def test_mass_error_during_swing() -> None:
    """无入参。复现开发时初始大动作造成的三次假冲击，要求整回合沿用 m33。"""
    samples = {s.key: s for s in brake_cases.plan("dev")}
    for key in ("changed-8750231", "changed-8750248", "changed-8750269"):
        rows = compare(samples[key], params=_params(), guard=design()["g13"])
        assert rows[-1]["entered"] is None


def _row(steady: str) -> dict:
    """给定外力结束后逐拍达标字符 steady，返回标记恢复和再次越线的测试记录。"""
    found = steady.find("11111111")
    trace = [{"pulse": 1, "stable": True}]
    trace.extend({"pulse": 0, "stable": flag == "1"} for flag in steady)
    row = {
        "trace": trace,
        "group": "pulse",
        "controller_id": "b12",
        "status": "success" if steady.endswith("11111111") else "timeout",
        "metrics": {"recovery_s": None if found < 0 else (8 + found) / 15},
        "post_du": 0.2,
    }
    _diagnose(row, len(trace))
    return row


def test_first_hold_and_denominators() -> None:
    """无入参。区分首次恢复、末窗成功与持续稳定，核查未恢复、末拍和二次越线。"""
    yes = _row("1" * 17)
    again = _row("1" * 8 + "0" + "1" * 8)
    last = _row("0" * 9 + "1" * 8)
    never = _row("0" * 10 + "1" * 7)
    assert again["first_hold"] == 9 and again["status"] == "success"
    assert not again["sustained"]
    assert last["sustained"] and last["last_only"]
    h = _hold([yes, again, last, never])
    assert h["rate"] == 0.5 and h["conditional"] == pytest.approx(2 / 3)
    assert _hold([never])["conditional"] is None
    _diagnose(yes, 19)
    assert not yes["sustained"]


def test_conditional_draws() -> None:
    """无入参。用可手算的配对块核查条件率的两个分母、区间和空值。"""
    a, b, c = _row("1" * 9), _row("1" * 8 + "0"), _row("0" * 9)
    draws = np.array([[0, 0], [0, 1], [1, 1]])
    d = _effect([a, c, b, b], [b, b, a, a], draws)
    assert d["sustained"][0] == -0.25
    assert d["conditional"][0] == pytest.approx(1 / 3 - 0.5)
    assert _effect([c, c, b, b], [b, b, a, a], draws)["conditional"] is None


def test_selection_guard() -> None:
    """无入参。确认提高成功率不能掩盖抖动、漏计历史回合或误接管。"""
    row = dict(
        failure=0,
        theta_rad=1,
        omega_rad_s=1,
        du_N=1,
        v_over=3,
        x_over=4,
        success=4,
        recovered=2,
    )
    hold = dict(false_start=0, premature=0, sustained=2, post_du=1)
    ref = {"groups": {"clean": {"success": 2}}, "all": row, "hold": hold}
    ok = dict(ref, all=dict(row, success=5, x_over=3))
    bad = dict(ok, hold=dict(hold, post_du=1.1), all=dict(row, success=9, x_over=2))
    assert not issues(ok, ref) and issues(bad, ref) == ["post_du"]
    data = dict(g13=ref, m33=ref, r22=ref, b11=bad, b12=ok)
    assert select(data) == "b12"
    ok["hold"] = dict(hold, false_start=1)
    assert select(data) == "b11"


def test_seeds_and_proof(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在 tmp_path 临时目录用 monkeypatch 验证历次种子、冻结内容与预审限制。"""
    cfg = brake_cases.settings()
    path = tmp_path / "spec.json"
    monkeypatch.setattr(brake_cases, "SPEC", path)
    for seed in (6750100, 7750031, 7751200, 9738033, cfg["replica"]["sensor"]):
        cfg["dev"]["initial"] = seed
        path.write_text(json.dumps(cfg))
        with pytest.raises(ValueError):
            brake_cases.settings()
    monkeypatch.setattr(brake_study, "FREEZE", path)
    monkeypatch.setattr(brake_study, "APPROVAL", tmp_path / "missing.json")
    params = {"b11": {}}
    monkeypatch.setattr(brake_study, "select", lambda _: "b11")
    path.write_text(
        json.dumps(
            dict(
                id="cart-brake-v1",
                sources={},
                parameters=params,
                order=["b11"],
                dev=params,
                selected="b11",
            )
        )
    )
    with pytest.raises(ValueError, match="预审"):
        brake_study.frozen({}, params, True)
    with pytest.raises(ValueError, match="冻结"):
        brake_study.frozen({"new": "bad"}, params, False)
