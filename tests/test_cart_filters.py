"""验证倒立摆滤波器的输入时序、离散预测与误差递推。"""

from __future__ import annotations

from math import nan, pi
from typing import cast

import pytest

from harness.benchmarks import cartpole as ref
from robot_control_lab.cart_filters import (
    DT,
    CartKalman,
    _predict_ekf,
    build_estimator,
    noise_covariances,
)
from robot_control_lab.core import Vector
from robot_control_lab.linear import KalmanFilter, StateSpace
from robot_control_lab.models._common import rk4
from robot_control_lab.observer import CartObserver

ZERO = (0.0, 0.0, 0.0, 0.0)
START = (0.07, -0.03, 0.21, -0.42)


def test_sensor_only() -> None:
    """无入参。确认原始、低通、旧估计器的选择，拒绝真值通道。"""
    assert build_estimator("raw") is None
    assert isinstance(build_estimator("current"), CartObserver)
    lowpass = build_estimator("lowpass")
    assert lowpass is not None
    assert lowpass.update(ZERO) == ZERO
    assert lowpass.update(START, (2.0,)) == pytest.approx([0.8 * x for x in START])
    with pytest.raises(ValueError):
        build_estimator("truth")


def test_noise_design() -> None:
    """无入参。检查每拍加速度同时影响位置和速度，测量按量程取标准差。"""
    np = pytest.importorskip("numpy")
    q, r = noise_covariances()
    assert DT == 1 / 15
    widths = np.array([4.8, 10.0, pi, 20.0])
    np.testing.assert_allclose(r, np.diag((widths * 0.0015) ** 2))
    expected = np.zeros((4, 4))
    for i, sigma in ((0, 0.03), (2, 0.09)):
        delta = sigma * np.array([DT * DT / 2, DT])
        expected[i : i + 2, i : i + 2] = np.outer(delta, delta)
    np.testing.assert_allclose(q, expected)


def test_linear_recursion() -> None:
    """无入参。用通用卡尔曼滤波器的预测校正结果核对多拍线性 KF。"""
    np = pytest.importorskip("numpy")
    pytest.importorskip("scipy")
    a, b = ref.linear_model()
    plant = StateSpace(a, tuple((u,) for u in b)).discrete(DT)
    q, r = noise_covariances()
    prior = plant.A @ r @ plant.A.T + q
    initial = plant.evaluate(START, (0.6,))
    # 从第二拍的先验开始，让通用滤波器逐次预测校正相同输入。
    oracle = KalmanFilter(
        plant, np.eye(4), q.tolist(), r.tolist(), initial, prior.tolist()
    )
    kf = build_estimator("kf")
    assert isinstance(kf, CartKalman)
    assert kf.update(START) == START
    np.testing.assert_array_equal(kf.covariance, r)
    for measurement, u in ((ZERO, 0.6), (START, -0.3), (ZERO, 1.0)):
        expected = oracle.update(measurement, (u,))
        np.testing.assert_allclose(kf.update(measurement, (u,)), expected)
        np.testing.assert_allclose(kf.covariance, oracle.covariance, atol=1e-15)


@pytest.mark.parametrize(("initial", "force"), [(ZERO, 0.0), (START, -3.5)])
def test_rk4_derivative(initial: Vector, force: float) -> None:
    """按初态 initial (四元组) 和实加力 force (float，N) 差分检查一步雅可比。"""
    np = pytest.importorskip("numpy")

    def step(state: Vector) -> Vector:
        """传入状态元组 state，返回单独积分的四维标称下一拍状态元组。"""
        return rk4(state, DT, lambda s: ref._motion(cast(ref.State, s), force))

    prior, jacobian = _predict_ekf(initial, force)
    np.testing.assert_allclose(prior, step(initial), atol=1e-14)
    epsilon = 1e-6
    numerical = np.empty((4, 4))
    for j, change in enumerate(epsilon * np.eye(4)):
        plus = step(tuple(initial + change))
        minus = step(tuple(initial - change))
        expected = np.subtract(plus, minus) / (2 * epsilon)
        numerical[:, j] = expected
    np.testing.assert_allclose(jacobian, numerical, rtol=0, atol=2e-9)

    # 用独立的差分矩阵核对 EKF 后验，防止回归到固定直立点雅可比。
    q, r = noise_covariances()
    projected = numerical @ r @ numerical.T + q
    gain = projected @ np.linalg.inv(projected + r)
    ekf = build_estimator("ekf")
    assert isinstance(ekf, CartKalman)
    ekf.update(initial)
    estimate = ekf.update(ZERO, (force,))
    np.testing.assert_allclose(estimate, prior - gain @ prior, atol=1e-9)
    np.testing.assert_allclose(ekf.covariance, projected - gain @ projected, atol=1e-12)


@pytest.mark.parametrize("method", ("kf", "ekf"))
def test_causal_update(method: str) -> None:
    """用滤波器名称 method (str) 核对首测、实加力和复位前后的一致性。"""
    np = pytest.importorskip("numpy")
    pytest.importorskip("scipy")
    observer = build_estimator(method)
    assert isinstance(observer, CartKalman)
    with pytest.raises(ValueError):
        observer.update(ZERO, (0.1,))
    assert observer.update(ZERO) == ZERO
    for action in (None, (), (nan,)):
        with pytest.raises(ValueError):
            observer.update(START, action)
    # 相同测量下，实加推力改变了估计。大新息不触发旧估计器的整组重置。
    estimate = observer.update(START, (1.5,))
    assert estimate != START
    first = observer.covariance.copy()
    assert np.all(np.linalg.eigvalsh(first) > 0)
    observer.update(ZERO, (1.0,))
    assert not np.allclose(first, observer.covariance)
    observer.reset()
    observer.update(ZERO)
    assert observer.update(START, (0.0,)) != estimate
    observer.reset()
    observer.update(ZERO)
    assert observer.update(START, (1.5,)) == estimate
    np.testing.assert_array_equal(observer.covariance, first)
