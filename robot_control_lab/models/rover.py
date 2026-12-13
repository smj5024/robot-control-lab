"""左右轮独立驱动的差速跟拍车，航向逆时针为正。"""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, exp, hypot, pi, sin

from ..controls import wrap_angle
from ..core import Channel, Vector
from ._common import Experiment

RADIUS = 0.05
TRACK = 0.30
FOLLOW_DISTANCE = 0.60


@dataclass(frozen=True)
class Rover(Experiment):
    """差速车。variant 选轨迹，scale 乘实际轮速，状态含位置、航向与速度。"""

    slip: bool = False
    dt = 0.05
    steps = 120
    states = (
        Channel("x", "m", -5, 5),
        Channel("y", "m", -5, 5),
        Channel("yaw", "rad", -pi, pi),
        Channel("speed", "m/s", -1, 1),
        Channel("yaw_rate", "rad/s", -6, 6),
    )
    targets = states
    actions = (Channel("left", "rad/s", -18, 18), Channel("right", "rad/s", -18, 18))
    initial = (0.0, 0.10, 0.0, 0.0, 0.0)
    tolerance = 0.15

    def reference(self, t: float) -> Vector:
        """输入 t (float，秒)，返回跟拍点 (x, y, 航向, 速度, 角速度) 元组。"""
        speed = 0.35 if self.variant == 5 else 0.45
        if self.variant == 1:
            yaw = wrap_angle(speed * t)
            return sin(yaw), 1 - cos(yaw), yaw, speed, speed
        if self.variant == 2:
            phase = 1.45 * t
            y = 0.22 * (1 - cos(phase))
            vy = 0.22 * 1.45 * sin(phase)
            ay = 0.22 * 1.45**2 * cos(phase)
            yaw_rate = speed * ay / (speed**2 + vy**2)
            return speed * t, y, atan2(vy, speed), hypot(speed, vy), yaw_rate
        if self.variant == 3 and t >= 2.5:
            # 突然改变参考切线方向，位置仍在拐角处连续。
            segment = speed * (t - 2.5)
            yaw = pi / 4
            return 2.5 * speed + segment * cos(yaw), segment * sin(yaw), yaw, speed, 0.0
        if self.variant == 4:
            x = speed * t + 0.11 * (1 - cos(2 * t))
            return x, 0.0, 0.0, speed + 0.22 * sin(2 * t), 0.0
        return speed * t, 0.0, 0.0, speed, 0.0

    def subject(self, t: float) -> Vector:
        """给定 t (float，秒)，返回跟拍点前方 0.60 m 的模拟对象位置 (x, y)。"""
        x, y, yaw, _, _ = self.reference(t)
        return x + FOLLOW_DISTANCE * cos(yaw), y + FOLLOW_DISTANCE * sin(yaw)

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """用 state (状态元组)、action (左右轮速元组) 推进，返回新状态。

        disturbance (float) 每单位附加 1 rad/s 的转向扰动。
        """
        x, y, yaw, speed, rate = state
        left, right = action
        if self.slip and 0.8 <= x < 1.4:
            left *= 0.55  # 低附着路段的左轮打滑。
        desired_v = self.scale * RADIUS * (left + right) / 2
        desired_w = self.scale * RADIUS * (right - left) / TRACK + disturbance
        response = 1 - exp(-self.dt / 0.10)
        v = speed + response * (desired_v - speed)
        w = rate + response * (desired_w - rate)
        travel = self.dt * (v + speed) / 2
        turn = self.dt * (w + rate) / 2
        x += travel * cos(yaw + turn / 2)
        y += travel * sin(yaw + turn / 2)
        return x, y, wrap_angle(yaw + turn), v, w

    def error(self, state: Vector, target: Vector) -> float:
        """输入 state、target 元组，返回车体与期望跟拍点的距离 float，单位 m。"""
        return hypot(state[0] - target[0], state[1] - target[1])

    def stable(self, state: Vector, target: Vector) -> bool:
        """输入 state、target 元组，返回位置、航向是否同时合格的 bool。"""
        angle_ok = abs(wrap_angle(target[2] - state[2])) <= 0.30
        return self.error(state, target) <= self.tolerance and angle_ok

    def failed(self, state: Vector) -> bool:
        """输入 state 元组，返回车体是否驶出 10 m 见方场地的 bool。"""
        return max(abs(state[0]), abs(state[1])) > 5


@dataclass
class Follower:
    """跟随控制器。属性 method (str) 选纯追踪或位姿反馈，params 为增益字典。"""

    method: str
    params: dict[str, float]

    def reset(self) -> None:
        """几何反馈无历史量，返回 None。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入 observation、target (五维位姿与速度元组)，返回左右轮速元组。"""
        x, y, yaw, _, _ = observation
        tx, ty, heading, desired_v, desired_w = target
        ahead = (tx - x) * cos(yaw) + (ty - y) * sin(yaw)
        side = (ty - y) * cos(yaw) - (tx - x) * sin(yaw)
        angle = wrap_angle(heading - yaw)
        v = desired_v * cos(angle) + self.params["k_position"] * ahead
        if self.method == "pursuit":
            # 在目标切线上取前视点，圆弧曲率为 2y / (x² + y²)。
            distance = self.params["lookahead"]
            px = ahead + distance * cos(angle)
            py = side + distance * sin(angle)
            curvature = 2 * py / max(px * px + py * py, 1e-8)
            w = v * curvature
        else:
            w = (
                desired_w
                + self.params["k_lateral"] * desired_v * side
                + self.params["k_heading"] * sin(angle)
            )
        return (v - TRACK * w / 2) / RADIUS, (v + TRACK * w / 2) / RADIUS
