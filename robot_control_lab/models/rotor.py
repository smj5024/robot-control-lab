"""平面双旋翼，地面为 z=0，向右倾斜为正。"""

from __future__ import annotations

from math import cos, pi, sin

from ..controls import PID, clamp
from ..core import Channel, Vector
from ..linear import LQR, StateSpace
from ._common import Experiment, rk4

GRAVITY = 9.8
MASS = 1.0
ARM = 0.20
INERTIA = 0.025


class Rotor(Experiment):
    """左右推力独立控制。variant 选起点和终点，scale 仅改变实际质量。"""

    dt = 0.025
    steps = 160
    states = (
        Channel("x", "m", -3, 3),
        Channel("z", "m", 0, 4),
        Channel("pitch", "rad", -pi / 2, pi / 2),
        Channel("vx", "m/s", -5, 5),
        Channel("vz", "m/s", -5, 5),
        Channel("omega", "rad/s", -10, 10),
    )
    targets = states[:2]
    actions = (Channel("left", "N", 0, 10), Channel("right", "N", 0, 10))
    tolerance = 0.12
    trim = (MASS * GRAVITY / 2,) * 2  # 延迟队列从标称悬停推力开始。

    @property
    def initial(self) -> Vector:
        """返回初始状态元组。前两例以反向倾角测试悬停恢复。"""
        pitch = (0.08, -0.08, 0.0, 0.0, 0.0, 0.0)[self.variant]
        return 0.0, 1.0, pitch, 0.0, 0.0, 0.0

    def reference(self, t: float) -> Vector:
        """输入 t (float，秒)，返回悬停、平移或升降任务的 (x, z) 目标元组。"""
        return (
            (0.0, 1.0),
            (0.0, 1.0),
            (0.4, 1.0),
            (-0.4, 1.0),
            (0.0, 1.4),
            (0.0, 0.6),
        )[self.variant]

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """用 state (状态元组)、action (左右推力元组) 推进一步，返回新状态。

        disturbance (float) 每单位为 2 N 水平外力。
        """
        left, right = action
        mass = MASS * self.scale
        acceleration = (left + right) / mass
        pitch_acceleration = (left - right) * ARM / INERTIA

        def derivative(values: Vector) -> Vector:
            """输入 values (状态元组)，返回六个状态的时间导数。"""
            _, _, pitch, vx, vz, omega = values
            ax = acceleration * sin(pitch) + 2 * disturbance / mass
            az = acceleration * cos(pitch) - GRAVITY
            return vx, vz, omega, ax, az, pitch_acceleration

        return rk4(state, self.dt, derivative)

    def error(self, state: Vector, target: Vector) -> float:
        """输入状态和目标元组，返回位置误差 float，单位 m。"""
        return ((state[0] - target[0]) ** 2 + (state[1] - target[1]) ** 2) ** 0.5

    def stable(self, state: Vector, target: Vector) -> bool:
        """输入状态和目标元组，返回位置、姿态和各速度是否同时合格的 bool。"""
        return (
            self.error(state, target) <= self.tolerance
            and abs(state[2]) <= 0.08
            and max(map(abs, state[3:])) <= 0.20
        )

    def failed(self, state: Vector) -> bool:
        """输入 state 元组，返回是否触地、侧翻或越界的 bool。"""
        x, z, pitch, *_ = state
        return abs(x) > 3 or not 0 < z <= 4 or abs(pitch) >= pi / 2


class RotorPID:
    """串级位置和姿态反馈。属性 height 为带积分的高度控制器。"""

    def __init__(self, params: dict[str, float]) -> None:
        """传入 params (位置、高度和姿态增益字典)，返回 None。"""
        self.params = params
        self.height = PID(
            params["height_kp"],
            params["height_ki"],
            params["height_kd"],
            dt=Rotor.dt,
            limits=(-6, 6),
        )

    def reset(self) -> None:
        """清零高度环积分，返回 None。"""
        self.height.reset()

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入 observation (六维元组)、target (x, z)，返回左右推力请求元组。"""
        x, z, pitch, vx, vz, omega = observation
        p = self.params
        ax = p["position_kp"] * (target[0] - x) - p["position_kd"] * vx
        pitch_ref = clamp(ax / GRAVITY, -0.45, 0.45)
        az = self.height.update(target[1] - z, -vz)
        # 补偿机身倾斜造成的竖直分力损失，再按期望俯仰角加速度分配差动推力。
        lift = MASS * (GRAVITY + az) / max(cos(pitch), 0.5)
        alpha = p["angle_kp"] * (pitch_ref - pitch) - p["angle_kd"] * omega
        delta = INERTIA * alpha / ARM
        return (lift + delta) / 2, (lift - delta) / 2


class RotorLQR:
    """悬停点离散反馈。属性 regulator (LQR) 含标称重力前馈。"""

    def __init__(self, params: dict[str, float]) -> None:
        """用 params (位置、俯仰及推力代价字典) 设计反馈增益，返回 None。"""
        import numpy as np

        a = np.zeros((6, 6))
        a[:3, 3:] = np.eye(3)
        a[3, 2] = GRAVITY
        b = np.zeros((6, 2))
        b[4] = 1 / MASS
        b[5] = ARM / INERTIA, -ARM / INERTIA
        system = StateSpace(a, b).discrete(Rotor.dt)
        q_pos = params["q_position"]
        q = np.diag([q_pos, q_pos, params["q_angle"], 5.0, 5.0, 0.4])
        r = np.eye(2) * params["r_control"]
        self.regulator = LQR(system, q, r, (MASS * GRAVITY / 2,) * 2)

    def reset(self) -> None:
        """重置反馈控制器，返回 None。"""
        self.regulator.reset()

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入 observation (六维元组)、target (x, z)，返回左右推力请求元组。"""
        return self.regulator.act(observation, (*target, 0.0, 0.0, 0.0, 0.0))
