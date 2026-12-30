"""以新息判别冲击，按扶杆、回中和稳态三个阶段安排 MPC 权重。"""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import isfinite

import numpy as np

from .cart_mpc import AppliedEstimate, CartMPC, MovePlan, MPCConfig
from .core import Vector
from .regulators import MatrixLQR


@dataclass(frozen=True)
class RecoveryConfig:
    """position、velocity 是回中权重，slew 是推力差惩罚，horizon 是最多生效拍数。

    rest_position 与 rest_velocity 为高噪声稳定期状态权重。
    quiet_slew 为低噪声力差惩罚。confirm 为确认冲击拍数。
    drift_mm 是预测偏离门限（mm），零表示不区分漂移。
    rest_slew 和 drift_slew 分别是高噪声稳定期和偏离时的力差代价。
    """

    position: float
    velocity: float
    slew: float
    horizon: int
    confirm: int = 1
    drift_mm: float = 0.0
    rest_slew: float = 17.0
    drift_slew: float = 9.0
    rest_position: float = 1.0
    rest_velocity: float = 1.45
    quiet_slew: float = 2.6

    def __post_init__(self) -> None:
        """无入参。拒绝非法权重和无界的回中时长。"""
        for v in (
            self.position,
            self.velocity,
            self.slew,
            self.rest_slew,
            self.drift_slew,
            self.rest_position,
            self.rest_velocity,
            self.quiet_slew,
        ):
            if not isfinite(v) or v <= 0:
                raise ValueError("回中权重应为正有限数")
        if type(self.horizon) is not int or not 1 <= self.horizon <= 60:
            raise ValueError("回中时长须为 1 至 60 个生效拍")
        if (
            type(self.confirm) is not int
            or self.confirm not in (1, 2, 3)
            or not 0 <= self.drift_mm <= 100
        ):
            raise ValueError("冲击确认拍数或预测位置门限非法")


class RecoveryMPC(CartMPC):
    """分阶段的倒立摆 MPC。phase 是本拍模式，remaining 记录回中预算。"""

    def __init__(
        self,
        base: MatrixLQR,
        observer: AppliedEstimate,
        nominal: MPCConfig,
        cfg: RecoveryConfig,
    ) -> None:
        """以冻结的 base、observer 和 nominal 初始化，cfg 定义冲击后的回中策略。"""
        super().__init__(
            base, observer, replace(nominal, slew=cfg.quiet_slew, noisy=0.0)
        )
        self.recovery = cfg
        rest = replace(nominal, position=cfg.rest_position, velocity=cfg.rest_velocity)
        self.regular = self.plan, MovePlan(observer, base, rest, cfg.rest_slew)
        # 在原反馈下预测约半秒后的位置。仅使用当前估计，区分缓慢漂移与主动回中。
        closed = observer.a - np.outer(observer.b, base.gain)
        self.look = np.linalg.matrix_power(closed, 8)[0]
        drift = replace(nominal, position=2.0, velocity=2.6)
        self.drift = MovePlan(observer, base, drift, cfg.drift_slew)
        weights = replace(nominal, position=cfg.position, velocity=cfg.velocity)
        self.return_plan = MovePlan(observer, base, weights, cfg.slew)

    def reset(self) -> None:
        """无入参。清空冲击记忆、安静拍数和回中进度，不复位共享估计器。"""
        super().reset()
        self.phase = "lqr"
        self.shocks = 0
        self.remaining = 0
        self.quiet = 0
        self.inside = 0

    def act(self, observation: Vector, target: Vector) -> Vector:
        """由四维状态估计 observation 和目标 target 计算本拍推力元组（N）。"""
        p = self.observer.probability
        # 在 LQR 扶杆期间也记住冲击。仅用当拍滤波后验，不能读取真实外力或时钟。
        self.shocks = self.shocks + 1 if p >= 0.5 else 0
        if self.shocks >= self.recovery.confirm:
            self.remaining = self.recovery.horizon
            self.inside = 0
        self.quiet = min(2, self.quiet + 1) if p < 0.1 else 0
        returning = self.remaining > 0 and self.quiet == 2
        if returning:
            # 两个噪声档同时切换，保留 m33 的能量递推和速度、力差约束。
            self.plan = self.noisy = self.return_plan
        else:
            self.plan, self.noisy = self.regular
            if self.recovery.drift_mm:
                x, v, t, r = observation
                predicted = self.look @ (x - target[0], v, t, r)
                if abs(predicted) * 1000 > self.recovery.drift_mm:
                    self.noisy = self.drift
        command = super().act(observation, target)
        self.phase = "lqr"
        if not self.active:
            self.inside = 0
            return command
        self.phase = "settle"
        if returning:
            self.phase = "recover"
            self.remaining -= 1
            x, v, angle, rate = observation
            close = (
                abs(x - target[0]) < 0.016
                and abs(v) < 0.04
                and abs(angle) < 0.014
                and abs(rate) < 0.07
            )
            self.inside = self.inside + 1 if close else 0
            if self.inside >= 3:
                self.remaining = 0
        return command
