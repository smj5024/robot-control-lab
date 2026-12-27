"""用冻结 LQR、独立闭环和原始代价复核无噪声线性 MPC。"""

from __future__ import annotations

from math import inf, nan

import pytest

from harness.benchmarks.cartpole import CONTROL_HZ, linear_model
from robot_control_lab.cases import Scenario
from robot_control_lab.linear import StateSpace
from robot_control_lab.simulation import Simulator

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")


def _system() -> StateSpace:
    """无入参。返回原标称倒立摆按控制周期零阶保持离散化的四状态模型。"""
    a, b = linear_model()
    return StateSpace(a, tuple((v,) for v in b)).discrete(1 / CONTROL_HZ)


@pytest.mark.parametrize("horizon", [1, 12, 24])
def test_lqr_equivalence(horizon: int) -> None:
    """按时域 horizon（拍）比对四个方向的反馈增益和整个非线性回合。"""
    from harness.estimation_cases import fixed_lqr
    from robot_control_lab.mpc import LinearMPC, Prediction, Tuning

    lqr = fixed_lqr()
    mpc = LinearMPC(Prediction(_system(), Tuning(horizon, lqr.q_diag, lqr.r_force)))
    # 直接求解时不经执行器。逐列验证超出电机量程的原始反馈也没有被截断。
    row = [mpc.solve(tuple(x))[0] for x in np.eye(4)]
    np.testing.assert_allclose(row, np.negative(lqr.gain), atol=1e-9, rtol=0)
    left, right = Simulator(Scenario("cartpole", 0)), Simulator(Scenario("cartpole", 0))
    a, b = left.reset(), right.reset()
    while not left.done:
        u, v = lqr.act(*a), mpc.act(*b)
        assert v == pytest.approx(u, abs=1e-9)
        assert abs(u[0]) < 10
        x, y = left.step(u), right.step(v)
        assert y.state == pytest.approx(x.state, abs=1e-9)
        assert right.done == left.done
        a, b = (x.observation, x.target), (y.observation, y.target)
    assert x.success and y.success


def test_actuator_feedback_and_reset() -> None:
    """无入参。首拍从零限差，随后使用实加力；复位后不可带入前回合记录。"""
    from robot_control_lab.mpc import LinearMPC, Prediction, Tuning

    pred = Prediction(_system(), Tuning(8, (200.0, 0.1, 600.0, 0.01)))
    mpc = LinearMPC(pred, limit=2.25, slew=0.6)
    obs, target = (0.2, 0.4, 0.19, 0.0), (0.0, 0.0)
    assert mpc.act(obs, target)[0] == pytest.approx(0.6)
    mpc.applied(-1.4)
    assert mpc.act(obs, target)[0] == pytest.approx(-0.8)
    assert mpc.previous == mpc.plan[0]
    assert max(abs(mpc.plan)) == pytest.approx(2.25)
    assert max(abs(np.diff(mpc.plan, prepend=-1.4))) <= 0.6 + 1e-8
    mpc.reset()
    assert mpc.previous == 0 and not mpc.plan.any()
    assert mpc.act(obs, target)[0] == pytest.approx(0.6)


def test_constrained_plan(monkeypatch: pytest.MonkeyPatch) -> None:
    """用 monkeypatch 切换求解路径。按原模型逐拍累加代价，对照独立 SciPy 解。"""
    from numpy import ndarray
    from scipy.linalg import solve_discrete_are
    from scipy.optimize import minimize

    from robot_control_lab.mpc import LinearMPC, Prediction, Tuning, controller

    sys = _system()
    cfg = Tuning(4, (2.0, 0.1, 4.0, 0.05), r=0.03, slew_cost=0.01)
    q = np.diag(cfg.q)
    terminal = solve_discrete_are(sys.A, sys.B, q, [[cfg.r]])
    start = (0.097, 0.19, 0.04, -0.02)
    previous, center, rail, penalty = -0.5, 0.08, 0.18, 5000.0

    def cost(u: ndarray) -> float:
        """输入整段推力向量 u（N），返回含实车绝对位置越轨罚项的总成本。"""
        state = np.array(start)
        total = cfg.r * (u @ u) + cfg.slew_cost * sum(np.diff(u, prepend=previous) ** 2)
        for force in u:
            total += state @ q @ state
            state = sys.A @ state + sys.B[:, 0] * force
            # 预测状态用相对误差，轨道边界在物理坐标中固定。
            total += penalty * max(abs(state[0] + center) - rail, 0.0) ** 2
        return float(total + state @ terminal @ state)

    reference = minimize(
        cost,
        np.zeros(4),
        method="SLSQP",
        bounds=[(-3.8, 3.8)] * 4,
        constraints={
            "type": "ineq",
            "fun": lambda u: 2.4 - np.abs(np.diff(u, prepend=previous)),
        },
        options={"ftol": 1e-12},
    )
    assert reference.success
    mpc = LinearMPC(
        Prediction(sys, cfg), limit=3.8, slew=2.4, rail=rail, penalty=penalty
    )
    mpc.applied(previous)
    expected = pytest.approx(reference.x, abs=2e-5)
    assert mpc.solve(start, center) == expected
    assert mpc.previous == previous
    monkeypatch.setattr(controller, "project", lambda *_: None)
    assert mpc.solve(start, center) == expected
    assert mpc.fallbacks >= 1


def test_invalid_mpc_inputs() -> None:
    """无入参。拒绝非法时域、维数、输入权重、限制、反馈与目标。"""
    from robot_control_lab.mpc import LinearMPC, Prediction, Tuning

    q = (1.0,) * 4
    model = _system()
    pred = Prediction(model, Tuning(3, q))
    with pytest.raises(ValueError):
        Tuning(0, q)
    with pytest.raises(ValueError):
        Tuning(3, q, r=0)
    with pytest.raises(ValueError):
        Prediction(model, Tuning(3, (1.0,)))
    with pytest.raises(ValueError):
        LinearMPC(pred, slew=inf)
    with pytest.raises(ValueError):
        LinearMPC(pred).applied(nan)
    with pytest.raises(ValueError):
        LinearMPC(pred).act((0.0,) * 4, (0.0, 0.1))
