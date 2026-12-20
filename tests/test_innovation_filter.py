"""仅用合成测量，独立核对新息滤波的双分支后验与因果时序。"""

from dataclasses import replace
from math import inf, nan, pi

import numpy as np
import pytest
from scipy.linalg import expm
from scipy.stats import multivariate_normal

from harness.benchmarks.cartpole import CONTROL_HZ, linear_model
from robot_control_lab.innovation import InnovationConfig, InnovationKalman

ZERO = (0.0,) * 4
CONFIG = InnovationConfig(0.012, 0.015, 0.70, 1.2)


def _matrices() -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """无入参。独立构造离散 A、单位推力响应列、平静 Q 和标称 R，使用 SI 单位。"""
    dt = 1 / CONTROL_HZ
    a, b = linear_model()
    continuous = np.zeros((5, 5))
    continuous[:4, :4] = a
    continuous[:4, 4] = b
    transition = expm(continuous * dt)
    force = transition[:4, 4]
    q = CONFIG.quiet_force**2 * np.outer(force, force)
    for offset, sigma in ((0, 0.003), (2, 0.009)):
        effect = sigma * np.array([dt**2 / 2, dt])
        q[offset : offset + 2, offset : offset + 2] += np.outer(effect, effect)
    r = np.diag((0.0015 * np.array([4.8, 10.0, pi, 20.0])) ** 2)
    return transition[:4, :4], force, q, r


def test_gaussian_branches() -> None:
    """无入参。分别完整求解两个四维 KF 和高斯密度，逐拍核对融合后的矩。"""
    a, b, q, r = _matrices()
    initial = (0.04, -0.13, 0.07, 0.24)
    observer = InnovationKalman(CONFIG)
    assert observer.update(initial) == initial
    state, covariance = np.array(initial), r.copy()
    p = 0.0
    ambiguous = False
    # 施加已知电机力，同时人为构造不同方向和大小的新息。中等偏差可检验
    # 两个分支均有权重时，后验协方差是否计入分支均值之间的差异。
    for motor, offset in ((0.7, 0.0), (-0.3, 0.7), (0.0, 1.8), (1.2, -0.5), (0.0, 0.0)):
        prediction = a @ state + b * motor
        prior = a @ covariance @ a.T + q
        measurement = prediction + offset * b + [0.001, -0.002, 0.001, 0.003]
        residual = measurement - prediction
        # 白化后做几何投影，避免直接套用实现中的秩一公式。
        root = np.linalg.cholesky(prior + r)
        direction = np.linalg.solve(root, b)
        z = direction @ np.linalg.solve(root, residual) / np.linalg.norm(direction)
        prior_p = (1 - p) * CONFIG.arrival + p * CONFIG.persistence
        means, matrices, weights = [], [], []
        for std, mass in ((0.0, 1 - prior_p), (CONFIG.shock_std, prior_p)):
            branch = prior + std**2 * np.outer(b, b)
            s = branch + r
            gain = np.linalg.solve(s, branch.T).T
            means.append(prediction + gain @ residual)
            matrices.append(branch - gain @ branch)
            density = multivariate_normal.pdf(measurement, mean=prediction, cov=s)
            weights.append(mass * density)
        p = weights[1] / sum(weights)
        state = (1 - p) * means[0] + p * means[1]
        covariance = np.zeros((4, 4))
        for i, weight in enumerate((1 - p, p)):
            diff = means[i] - state
            covariance += weight * (matrices[i] + np.outer(diff, diff))
        ambiguous |= bool(0.05 < p < 0.95)
        result = observer.update(tuple(measurement), (motor,))
        assert observer.probability == pytest.approx(p, rel=1e-9, abs=1e-12)
        assert observer.z == pytest.approx(z, abs=1e-10)
        np.testing.assert_allclose(result, state, rtol=1e-9, atol=1e-12)
        np.testing.assert_allclose(
            observer.covariance, covariance, rtol=1e-8, atol=1e-14
        )
    assert ambiguous


def test_shock_symmetry_and_quiet_recovery() -> None:
    """无入参。强冲击不溢出，正负镜像估计对称，新息归零后回到平静。"""
    a, b, _, _ = _matrices()
    left, right = InnovationKalman(CONFIG), InnovationKalman(CONFIG)
    for observer in (left, right):
        observer.update(ZERO)
        for _ in range(20):
            assert observer.update(ZERO, (0.0,)) == ZERO
            assert observer.z == 0 and observer.probability < CONFIG.arrival

    # 极大合成偏差用于检查指数保护，不对应实验登记中的真实脉冲。
    shock = b * 40
    positive = right.update(tuple(shock), (0.0,))
    negative = left.update(tuple(-shock), (0.0,))
    assert right.z > 0 and left.z == pytest.approx(-right.z)
    assert left.probability == right.probability == 1.0
    np.testing.assert_allclose(negative, np.negative(positive))
    np.testing.assert_allclose(left.covariance, right.covariance)
    np.testing.assert_allclose(right.covariance, right.covariance.T, atol=1e-15)
    assert np.linalg.eigvalsh(right.covariance).min() > 0
    # 只提供与下一拍预测一致的测量，检查概率不会永久卡在冲击状态。
    for _ in range(12):
        positive = right.update(tuple(a @ positive), (0.0,))
    assert right.probability < CONFIG.arrival


def test_reset_and_invalid_inputs() -> None:
    """无入参。拒绝缺失和非法输入，复位后首测、协方差与模式记忆全部重置。"""
    _, b, _, r = _matrices()
    observer = InnovationKalman(CONFIG)
    with pytest.raises(ValueError):
        observer.update(ZERO, (1.0,))
    assert observer.update(ZERO) == ZERO
    for action in (None, (), (nan,), (1.0, 2.0)):
        with pytest.raises(ValueError):
            observer.update(ZERO, action)
    for measurement in ((), (nan, 0.0, 0.0, 0.0)):
        with pytest.raises(ValueError):
            observer.update(measurement, (0.0,))
    assert observer.probability == observer.z == 0.0
    np.testing.assert_allclose(observer.covariance, r)
    observer.update(tuple(b * 2), (0.0,))
    assert observer.probability > 0.9
    observer.reset()
    assert observer.probability == observer.z == 0.0
    np.testing.assert_allclose(observer.covariance, r)
    assert observer.update(tuple(b)) == tuple(b)


def test_invalid_config() -> None:
    """无入参。拒绝无效的转移概率、负标准差及非有限数。"""
    for key, value in (
        ("quiet_force", -0.01),
        ("quiet_force", inf),
        ("shock_std", 0.0),
        ("shock_std", nan),
        ("arrival", 0.0),
        ("arrival", CONFIG.persistence),
        ("persistence", 1.0),
        ("persistence", nan),
    ):
        with pytest.raises(ValueError):
            replace(CONFIG, **{key: value})
