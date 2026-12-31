"""验证当前唯一倒立摆 MPC 的切换、实加力回读和三种反馈的完整轨迹。"""

from __future__ import annotations

from dataclasses import replace
from math import inf, radians

import pytest

from harness.feedback_cases import NoiseCase

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")


def test_one_default() -> None:
    """无入参。检查 SDK、演示与冻结的近直立权重一致，旧研究参数未变。"""
    from harness import cartpole_default as lab
    from harness.feedback_study import policies
    from harness.noisy_mpc_schedule import LOCAL
    from robot_control_lab.cartpole_mpc import LOCAL as installed

    archived = policies()
    current = lab.policies()
    assert set(current) == {"pid", "lqr", "mpc"}
    assert current["mpc"] == installed == LOCAL != archived["mpc"]
    for name in ("pid", "lqr"):
        assert current[name] == archived[name]


@pytest.mark.parametrize(
    "case",
    [
        NoiseCase(83, 6, pulse=1.8),
        NoiseCase(84, -7, mass=1.1, length=0.9, slew=2),
        NoiseCase(85, 5, scale=0, motor=0),
        NoiseCase(86, 48, limit=1),
    ],
)
def test_local_trajectory(case: NoiseCase) -> None:
    """输入手写工况 case，75 Hz 下逐拍检查状态、控制、恢复及越界记录。"""
    from harness.cartpole_default import simulate
    from harness.noisy_mpc_schedule import make_schedule, run_schedule
    from robot_control_lab.impact_filter import ImpactKalman

    expected = run_schedule(case, make_schedule(case, "local"))
    actual = simulate(case, estimator=ImpactKalman(case.scale))
    assert actual == expected
    if case.limit == 1:
        assert actual[0]["status"] == "failed"
    else:
        assert len(actual[1]) == 90


@pytest.mark.parametrize("filtered", [False, True])
def test_raw_and_filtered(filtered: bool) -> None:
    """输入同频滤波开关 filtered，用各拍估计和上拍实际推力独立复核请求。"""
    from harness.cartpole_default import simulate
    from harness.noisy_mpc_schedule import make_schedule
    from robot_control_lab.cart_filter import CartKalman

    case = NoiseCase(87, 5)
    reference = make_schedule(case, "local")
    row, trace = simulate(case, estimator=CartKalman() if filtered else None)
    assert row["status"] in ("success", "timeout")
    previous = 0.0
    used = set()
    for step in trace:
        observed = tuple(step[8:12])
        solver = reference.choose(observed, previous)
        used.add(solver)
        solver.applied(previous)
        assert step[12] == pytest.approx(solver.solve(observed)[0], abs=1e-9)
        previous = step[13]
    assert used == {reference.nominal, reference.calm}


@pytest.mark.parametrize("horizon", [6, 12, 18])
def test_user_weights(horizon: int) -> None:
    """输入预测拍数 horizon，核对起步只同步拍数、近直立才用用户权重。"""
    from harness.cartpole_default import controller
    from harness.clean_trials import controller as fixed
    from harness.feedback_study import policies
    from robot_control_lab.mpc import Tuning

    case = NoiseCase(88, 5).clean()
    settings = Tuning(horizon, (170.0, 1.5, 600.0, 0.2), 1.5, 0.4)
    startup = replace(policies()["mpc"], horizon=horizon)
    current = controller(case, settings)
    for deg, tuning in [(2.0, settings), (-2.001, startup)]:
        obs = (0.0, 0.0, radians(deg), 0.0)
        expected = fixed(case, tuning).solve(obs)
        assert len(expected) == horizon
        np.testing.assert_allclose(current.solve(obs), expected, atol=1e-10)


def test_clean_and_noise_disabled() -> None:
    """无入参。无噪声与关闭两路噪声时，验证两种记录格式的真值和动作相同。"""
    from harness.cartpole_default import episode, simulate

    case = NoiseCase(89, 12, scale=0, motor=0)
    clean, history, times = episode(case.clean())
    row, trace = simulate(case)
    assert clean["status"] == row["status"] == "success"
    assert len(times) == len(history) == len(trace) == 90
    for a, b in zip(history, trace, strict=True):
        assert a[:6] == b[14:18] + b[12:14]


def test_reset_and_readback() -> None:
    """无入参。大推力回读应切回起步参数，复位后不携带上回合的力差记忆。"""
    from robot_control_lab.cartpole_mpc import CartpoleMPC

    policy = CartpoleMPC(slew=0.5)
    obs = (0.0,) * 4
    target = (0.0, 0.0)
    policy.applied(1.4)
    assert policy.act(obs, target)[0] >= 0.9 - 1e-7
    assert policy.schedule.nominal.previous == 1.4
    policy.reset()
    assert policy.previous == 0 and not policy.plan.any()
    assert policy.act(obs, target) == (0.0,)
    with pytest.raises(ValueError):
        policy.applied(inf)
    with pytest.raises(ValueError):
        policy.act(obs, (0.0, 0.1))


def test_retry(monkeypatch: pytest.MonkeyPatch) -> None:
    """输入替换器 monkeypatch，模拟首次退化并检查缩放后整段力约束。"""
    from robot_control_lab.cartpole_mpc import CartpoleMPC
    from robot_control_lab.mpc import LinearMPC

    obs = (0.0, 0.0, 0.08, 0.03)
    policy = CartpoleMPC(slew=1.0)
    policy.applied(0.55)
    expected = policy.solve(obs)
    original = LinearMPC.solve

    def fail_first(solver: LinearMPC, error: tuple, center: float = 0.0) -> np.ndarray:
        """按求解器 solver、误差 error 和目标中心 center 返回缩放后的推力。"""
        if solver is policy.schedule.nominal:
            raise ArithmeticError("模拟退化")
        return original(solver, error, center)

    monkeypatch.setattr(LinearMPC, "solve", fail_first)
    np.testing.assert_allclose(policy.solve(obs), expected, atol=1e-8)
    assert policy.previous == 0.55
