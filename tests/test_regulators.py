"""核对倒立摆增益、采样方式、反馈方向和 PID 的积分隔离。"""

import math

import numpy as np
import pytest
from scipy.signal import cont2discrete

from controllers.traditional.lqr import LQR
from harness.benchmarks.cartpole import CONTROL_HZ, linear_model
from robot_control_lab.regulators import MatrixLQR, regulator


def test_sampled_gain() -> None:
    """独立离散化并迭代 Riccati 方程，核验非等权 Q 的增益和闭环极点。"""
    a, b = linear_model()
    ad, bd, *_ = cont2discrete(
        (np.array(a), np.array(b)[:, None], np.eye(4), np.zeros((4, 1))),
        1 / CONTROL_HZ,
        method="zoh",
    )
    q = np.diag([22.0, 3.0, 7.0, 0.8])
    r = 0.17
    p = q.copy()
    # 与生产代码的代数方程求解器分开，直接做有限时域递推。
    for _ in range(500):
        gain = (bd.T @ p @ ad) / (r + bd.T @ p @ bd)
        p = q + ad.T @ p @ (ad - bd @ gain)
    policy = MatrixLQR(q_position=22, q_velocity=3, q_angle=7, q_omega=0.8, r_force=r)
    assert policy.gain == pytest.approx(gain[0], rel=1e-9)
    assert policy.radius == pytest.approx(max(abs(np.linalg.eigvals(ad - bd @ gain))))
    assert 0 < policy.radius < 1


def test_euler_equivalence() -> None:
    """欧拉离散设计能复现教学参数，零阶保持下采用不同的增益。"""
    prior = LQR(q_angle=2.0, r_force=0.15)
    euler = MatrixLQR(discretization="euler", q_angle=2.0, r_force=0.15)
    assert euler.gain == pytest.approx(prior.gain, abs=1e-8)
    sampled = MatrixLQR(q_angle=2.0, r_force=0.15)
    assert sampled.gain != pytest.approx(euler.gain)


def test_common_weight_scale() -> None:
    """Q 和 R 同倍放大时最优反馈保持不变，避免将等价参数重复计数。"""
    scaled = MatrixLQR(q_position=10, q_velocity=10, q_angle=10, q_omega=10, r_force=1)
    assert scaled.gain == pytest.approx(MatrixLQR().gain)


def test_lqr_action() -> None:
    """核验状态顺序、相对目标方向和未经执行器限幅的推力。"""
    policy = regulator("lqr", {"q_angle": 3.0})
    assert isinstance(policy, MatrixLQR)
    assert policy.discretization == "zoh"
    assert policy.act((0.2, 0, 0.1, 0), (0.2, 0.1)) == (0.0,)
    request = policy.act((0.2, 0, 0.6, 0), (0.2, 0.1))[0]
    assert request == pytest.approx(-0.5 * policy.gain[2])
    assert request > 10.0
    with pytest.raises(ValueError):
        policy.act((0.0, 0.0, 0.0, math.nan), (0.0, 0.0))


@pytest.mark.parametrize(
    "field", ("q_position", "q_velocity", "q_angle", "q_omega", "r_force")
)
@pytest.mark.parametrize("bad", (math.inf, math.nan, 0, -1, True))
def test_invalid_weight(field: str, bad: float) -> None:
    """传入权重名 field 与非法数值 bad，确认每个通道都拒绝错误输入。"""
    with pytest.raises(ValueError):
        regulator("lqr", {field: bad})


def test_invalid_config() -> None:
    """未知的控制器、权重和离散化方法应报错。"""
    with pytest.raises(ValueError):
        regulator("lqi", {})
    with pytest.raises(ValueError):
        regulator("lqr", {"q_omgea": 3.0})
    with pytest.raises(ValueError):
        MatrixLQR(discretization="rk4")


def test_custom_pid() -> None:
    """核验内外环五项增益、目标角限制、抗积分饱和与各回合重置。"""
    gains = {
        "position_kp": 0.2,
        "position_ki": 0.03,
        "position_kd": 0.05,
        "angle_kp": 50.0,
        "angle_kd": 9.0,
        "tilt_limit_rad": 0.1,
    }
    policy = regulator("pid", gains)
    target = (0.0, 0.0)
    zero = (0.0,) * 4
    assert policy.act((1.0, 0.0, 0.0, 0.0), target) == (5.0,)
    # 先触发目标角饱和，再触发推力饱和。均不可累积正向偏移。
    assert policy.act((0.1, 0.0, 0.3, 0.0), target)[0] > 10.0
    assert policy.act(zero, target) == (0.0,)
    action = policy.act((0.1, 0.2, 0.04, -0.1), target)[0]
    integral = 0.03 * 0.1 / CONTROL_HZ
    assert action == pytest.approx(50 * (0.04 + 0.02 + 0.01 + integral) - 0.9)
    assert policy.act(zero, target)[0] == pytest.approx(50 * integral)
    assert regulator("pid", gains).act(zero, target) == (0.0,)
    policy.reset()
    assert policy.act(zero, target) == (0.0,)
