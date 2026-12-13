"""可改变质量与长度的倒立摆，沿用历史约定的角度和控制器。"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, isfinite, pi, radians, sin

from controllers.traditional.lqr import LQR
from controllers.traditional.pid import PID, PIDGains
from harness.benchmarks import cartpole as original

from ..core import Channel, Vector
from ._common import Experiment, rk4


@dataclass(frozen=True)
class CartPole(Experiment):
    """直立平衡。variant 选角度，scale 同比例改变小车质量和杆半长。"""

    length_scale: float | None = None

    def __post_init__(self) -> None:
        """检查单独指定的杆长倍率 length_scale，不指定时随质量倍率变化。"""
        super().__post_init__()
        factor = self.length_scale
        if factor is not None and (not isfinite(factor) or factor <= 0):
            raise ValueError("杆长倍率须为正的有限数")

    dt = 1 / original.CONTROL_HZ
    steps = original.DURATION_S * original.CONTROL_HZ
    states = (
        Channel("x", "m", -2.4, 2.4),
        Channel("v", "m/s", -5, 5),
        Channel("theta", "rad", -pi / 2, pi / 2),
        Channel("omega", "rad/s", -10, 10),
    )
    targets = (states[0], states[2])
    actions = (Channel("force", "N", -10, 10),)
    tolerance = radians(1.0)

    @property
    def initial(self) -> Vector:
        """返回初始状态 (位置、速度、倾角、角速度)，角度使用弧度。"""
        angle = (5, -5, 10, -10, 15, -15)[self.variant]
        return 0.0, 0.0, radians(angle), 0.0

    def reference(self, t: float) -> Vector:
        """给定 t (float，秒)，返回目标位置和倾角 (0, 0) 元组。"""
        return 0.0, 0.0

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """输入 state (四维元组)、action (电机力元组)，返回下一拍状态。

        disturbance (float) 每单位为 4 N 外力，限幅后叠加。
        """
        (motor,) = action
        force = motor + 4.0 * disturbance
        mass = original.CART_MASS * self.scale + original.POLE_MASS
        factor = self.scale if self.length_scale is None else self.length_scale
        length = original.HALF_LENGTH * factor
        moment = original.POLE_MASS * length
        inertia = 4 * original.POLE_MASS * length**2 / 3

        def derivative(x: Vector) -> Vector:
            """将 x (四维状态元组) 代入耦合方程，返回状态导数元组。"""
            _, velocity, theta, omega = x
            cross = moment * cos(theta)
            det = mass * inertia - cross**2
            horizontal = force + moment * sin(theta) * omega**2
            torque = moment * original.GRAVITY * sin(theta)
            ax = (inertia * horizontal - cross * torque) / det
            alpha = (mass * torque - cross * horizontal) / det
            return velocity, ax, omega, alpha

        for _ in range(original.SUBSTEPS):
            if self.scale == 1.0 and factor == 1.0:
                x, v, theta, omega = state
                state = original._rk4((x, v, theta, omega), force)
            else:
                state = rk4(state, original.PHYSICS_DT, derivative)
            if self.failed(state):
                break
        return state

    def error(self, state: Vector, target: Vector) -> float:
        """输入 state 和 target 元组，返回杆角绝对误差 float，单位 rad。"""
        return abs(state[2] - target[1])

    def stable(self, state: Vector, target: Vector) -> bool:
        """输入状态和目标元组，返回四个状态是否在历史稳定带内的 bool。"""
        x, v, theta, omega = state
        return original.is_in_stable_band((x - target[0], v, theta - target[1], omega))

    def failed(self, state: Vector) -> bool:
        """输入 state (四维元组)，返回小车或摆杆是否越界的 bool。"""
        return (
            abs(state[0]) > original.TRACK_LIMIT or abs(state[2]) > original.ANGLE_LIMIT
        )


class Balance:
    """复用已有 PID 或 LQR，属性 policy 为旧版控制器实例。"""

    def __init__(self, method: str, params: dict[str, float]) -> None:
        """根据 method (str) 和 params (参数字典) 初始化直立控制器，返回 None。"""
        self.policy = PID(PIDGains(**params)) if method == "pid" else LQR(**params)

    def reset(self) -> None:
        """清空原控制器状态，返回 None。"""
        self.policy.reset()

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入 observation (四维元组) 和 target (位置、杆角)，返回推力请求元组。"""
        x, v, theta, omega = observation
        states = x - target[0], v, theta - target[1], omega
        return (self.policy.act(dict(zip(original.FIELDS, states, strict=True))),)
