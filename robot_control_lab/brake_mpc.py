"""倒立摆受扰后回中。稳态完整复用原 MPC，接近中心时逐级加大制动。"""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import isfinite

from .cart_mpc import AppliedEstimate, CartMPC, MovePlan, MPCConfig
from .core import Vector
from .regulators import MatrixLQR

LEVELS = 8


@dataclass(frozen=True)
class BrakeConfig:
    """回中参数。position、velocity、slew 为远端位置、速度和相邻推力差权重。

    near_velocity、near_slew 为近端速度和力差权重，均为正实数。
    radius_mm 是开始制动的距离（mm），horizon 和 dwell 为生效与退出拍数。
    """

    position: float
    velocity: float
    slew: float
    near_velocity: float
    near_slew: float
    radius_mm: float
    horizon: int
    dwell: int = 4

    def __post_init__(self) -> None:
        """无入参。拒绝布尔值、非法权重、反向制动和不合理的生效范围。"""
        for x in (
            self.position,
            self.velocity,
            self.slew,
            self.near_velocity,
            self.near_slew,
            self.radius_mm,
        ):
            if type(x) not in (int, float) or not isfinite(x) or not 0 < x <= 200:
                raise ValueError("权重与制动距离必须为正有限数，且不超过 200")
        if self.near_velocity <= self.velocity or self.near_slew < self.slew:
            raise ValueError("制动时应提高速度权重，保持或提高力差权重")
        if not 20 <= self.radius_mm <= 100:
            raise ValueError("制动距离须为 20 至 100 mm")
        if type(self.horizon) is not int or type(self.dwell) is not int:
            raise ValueError("拍数须为整数")
        if not 1 <= self.dwell <= self.horizon <= 60:
            raise ValueError("生效上限须覆盖退出确认时间，且不超过 60 拍")


class BrakeMPC(CartMPC):
    """受扰回中控制器。level 为当前制动档位，remaining 为剩余回中拍数。

    phase 分为 lqr、settle、recover。判别冲击只使用当拍滤波器输出。
    """

    def __init__(
        self,
        base: MatrixLQR,
        observer: AppliedEstimate,
        nominal: MPCConfig,
        brake: BrakeConfig,
    ) -> None:
        """传入反馈 base、估计器 observer、原参数 nominal 与回中设置 brake。"""
        super().__init__(base, observer, nominal)
        self.brake = brake
        self._plans: dict[int, MovePlan] = {}

    def reset(self) -> None:
        """无入参。清除冲击、安静拍与制动进度，估计器由仿真器单独重置。"""
        super().reset()
        self.phase = "lqr"
        self.remaining = self.level = self.inside = 0
        self.streak = self.quiet = 0
        self.direction = 0

    def _armed(self) -> bool:
        """无入参。返回是否已确认同向冲击并连续两拍平静，允许进入回中。"""
        p, z = self.observer.probability, self.observer.z
        direction = 0
        if p >= 0.8 and z != 0:
            direction = 1 if z > 0 else -1
        # 初次强力扶杆时模型偏差也可能产生同向新息。只从上一拍已进入
        # 局部 MPC 的状态开始确认，后续两拍允许 LQR 接管，不读取外力真值。
        if not direction:
            self.streak = 0
        elif direction == self.direction and self.streak:
            self.streak += 1
        else:
            self.streak = int(self.active)
        self.direction = direction
        if self.streak >= 3:
            self.remaining = self.brake.horizon
            self.level = self.inside = 0
        self.quiet = min(2, self.quiet + 1) if p < 0.1 else 0
        return self.remaining > 0 and self.quiet == 2

    def _next_level(self, x: float, v: float) -> int:
        """由位置误差 x（m）、车速 v（m/s）返回下一制动档位，范围 0 到 8。"""
        # 向内运动时提前约 0.15 s 制动。进度单调，每个生效拍最多增加两档。
        distance = abs(x) - (0.15 * abs(v) if x * v < 0 else 0.0)
        radius = self.brake.radius_mm / 1000
        progress = max(0.0, min(1.0, (radius - distance) / (radius - 0.012)))
        smooth = progress**2 * (3 - 2 * progress)
        return max(self.level, min(self.level + 2, round(LEVELS * smooth)))

    def _plan(self, level: int) -> MovePlan:
        """按制动档位 level（0 至 8）返回共享原动力学和力差约束的预测规划器。"""
        if level not in self._plans:
            cfg = self.brake
            w = level / LEVELS
            velocity = cfg.velocity + (cfg.near_velocity - cfg.velocity) * w
            slew = cfg.slew + (cfg.near_slew - cfg.slew) * w
            weights = replace(self.cfg, position=cfg.position, velocity=velocity)
            self._plans[level] = MovePlan(self.observer, self.base, weights, slew)
        return self._plans[level]

    def act(self, observation: Vector, target: Vector) -> Vector:
        """由四状态估计 observation 和位置、角度目标 target 返回单元素推力元组（N）。"""
        x, v, angle, rate = observation
        x -= target[0]
        returning = self._armed()
        # 保持 m33 的测量能量递推与约束，仅对本拍求解器做临时替换。
        regular = self.plan, self.noisy
        level = self._next_level(x, v) if returning else 0
        try:
            if returning:
                self.plan = self.noisy = self._plan(level)
            command = super().act(observation, target)
        finally:
            self.plan, self.noisy = regular
        self.phase = "settle" if self.active else "lqr"
        if not (self.active and returning):
            self.inside = 0
            return command

        # 直通扶杆不消耗回中预算。提前退出只看估计，不能使用评分端的真实稳定标志。
        self.phase = "recover"
        self.level = level
        self.remaining -= 1
        close = (
            abs(x) < 0.016 and abs(v) < 0.04 and abs(angle) < 0.014 and abs(rate) < 0.07
        )
        self.inside = self.inside + 1 if close else 0
        if self.inside >= self.brake.dwell:
            self.remaining = 0
        return command
