"""核对倒立摆观测器的预测、校正、突变响应与回合隔离。"""

from math import nan, pi

import pytest

from harness.benchmarks import cartpole
from robot_control_lab.core import Estimator, Vector
from robot_control_lab.models.cartpole import CartPole
from robot_control_lab.observer import _GAIN, CartObserver

ZERO = (0.0, 0.0, 0.0, 0.0)


def test_steady_gain() -> None:
    """从连续直立模型、噪声和采样周期复算稳态增益，推理本身无需矩阵库。"""
    np = pytest.importorskip("numpy")
    la = pytest.importorskip("scipy.linalg")
    a, _ = cartpole.linear_model()
    dt = 1 / cartpole.CONTROL_HZ
    discrete = la.expm(np.array(a) * dt)

    # 每拍未知的线、角加速度按常值处理，分别积分到位置与速度。
    g = np.array([[dt / 2, 0], [1, 0], [0, dt / 2], [0, 1]]) * dt
    q = g @ np.diag([0.03**2, 0.09**2]) @ g.T
    r = np.diag(np.square([0.0072, 0.015, 0.0015 * pi, 0.03]))
    p = la.solve_discrete_are(discrete.T, np.eye(4), q, r)
    expected = la.solve((p + r).T, p.T).T
    np.testing.assert_allclose(_GAIN, expected, atol=1e-10, rtol=1e-9)


def test_reset_and_velocity_noise() -> None:
    """检查首拍使用实测值、车速小扰动被平滑、复位后不沿用上次状态。"""
    observer: Estimator = CartObserver()
    assert observer.update(ZERO) == ZERO
    measured = (0.0, 0.015, 0.0, 0.0)
    corrected = observer.update(measured, (0.0,))
    assert 0 < corrected[1] < measured[1] / 4
    observer.reset()
    assert observer.update(measured) == measured
    assert observer.update(ZERO) == ZERO


def test_force_prediction() -> None:
    """检查上一拍实加推力参与预测，并用高频物理积分独立核对一步误差。"""
    plant = CartPole()
    observer = CartObserver()
    initial = (0.02, -0.025, 0.17, 0.03)
    observer.update(initial)
    actual = plant.advance(initial, (1.2,), 0.0)
    # 注入小车速测量误差，排除直接返回测量也能通过检查的情况。
    measured = (actual[0], actual[1] + 0.01, actual[2], actual[3])
    estimated = observer.update(measured, (1.2,))
    expected = tuple(x + row[1] * 0.01 for x, row in zip(actual, _GAIN, strict=True))
    assert estimated == pytest.approx(expected, abs=3e-6)


def test_unseen_impulse() -> None:
    """外力只作用于仿真对象，观测器凭异常测量差在当拍修正预测。"""
    observer = CartObserver()
    observer.update(ZERO)
    measured = CartPole().advance(ZERO, (0.0,), 0.6)
    assert measured[1] > 0.1
    assert observer.update(measured, (0.0,)) == measured


@pytest.mark.parametrize(
    ("measurement", "force"),
    [((1.0,), (0.0,)), ((nan, 0.0, 0.0, 0.0), None), (ZERO, ()), (ZERO, (nan,))],
)
def test_invalid_input(measurement: Vector, force: Vector | None) -> None:
    """检查测量和可选力元组的维度、有限性，拒绝时原有估计保持不变。"""
    observer = CartObserver()
    observer.update(ZERO)
    with pytest.raises(ValueError):
        observer.update(measurement, force)
    assert observer.update(ZERO, (0.0,)) == ZERO
