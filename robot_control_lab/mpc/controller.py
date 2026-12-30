"""独立滚动优化。只用当前观测、平衡目标、硬件规格与上拍实加力。"""

from __future__ import annotations

from math import isfinite

import numpy as np

from ..core import Vector
from ..simulation import vector
from .prediction import Prediction, Tuning
from .solver import fallback, project

__all__ = ["LinearMPC", "Tuning"]


class LinearMPC:
    """单输入 MPC。prediction 为预测器，previous 记录实际输入，plan 保存最近规划。"""

    def __init__(
        self,
        prediction: Prediction,
        *,
        limit: float | None = None,
        slew: float | None = None,
        rail: float | None = None,
        penalty: float = 50000.0,
    ) -> None:
        """设置预测器、输入幅值、每拍力差、首状态边界和越界权重，返回 None。

        limit、slew 为输入单位，rail 为位置单位。None 关闭对应限制。
        """
        for value in (limit, slew, rail, penalty):
            if value is not None and (not isfinite(value) or value <= 0):
                raise ValueError("约束幅值和越界权重必须为有限正数")
        self.prediction = p = prediction
        self.penalty = penalty
        n = len(p.free)
        rows: list[np.ndarray] = []
        bounds = []
        shift: list[np.ndarray] = []
        self.inputs = len(p.free[0])
        for array, cap in ((np.eye(n), limit), (p.diff, slew), (p.position, rail)):
            if cap is None:
                continue
            offset = np.zeros((n, self.inputs))
            if array is p.diff:
                offset[:, -1] = -p.first
            if array is p.position:
                offset[:, :-1] = p.offset
            rows.extend((array, -array))
            shift.extend((offset, -offset))
            bounds.extend([cap] * (2 * n))
        self.bounds = np.asarray(bounds)
        self.hard = len(bounds) - (2 * n if rail is not None else 0)
        self.rail = rail
        if rows:
            self.g = np.vstack(rows)
            self.gain = self.g @ p.free + np.vstack(shift)
            self.matrix = self.g @ p.inverse
            self.gram = self.matrix @ self.matrix.T
            # 对预测车位使用二次软约束；仿真中真实越轨仍判物理失败。
            if rail is not None:
                tail = self.gram[self.hard :, self.hard :]
                tail[:] = tail + np.eye(2 * n) / penalty
        self.reset()

    def reset(self) -> None:
        """无入参。清零初始力、规划和约束求解计数，返回 None。"""
        self.previous = 0.0
        self.plan = np.zeros(len(self.prediction.free))
        self.constrained = self.fallbacks = 0

    def applied(self, value: float) -> None:
        """接收上拍执行器实加力 value（N），更新增量参照，无返回值。"""
        if not isfinite(value):
            raise ValueError("实际输入必须有限")
        self.previous = value

    def solve(self, error: Vector, center: float = 0.0) -> np.ndarray:
        """按状态误差元组 error 和平衡位置 center 求完整输入序列，不更新实加力。"""
        p = self.prediction
        if not isfinite(center):
            raise ValueError("平衡位置必须有限")
        z = np.asarray((*vector(error, self.inputs - 1), self.previous))
        u = p.free @ z
        if not self.bounds.size:
            return u
        excess = self.gain @ z - self.bounds
        if self.rail is not None:
            excess[self.hard : self.hard + len(u)] += center
            excess[self.hard + len(u) :] -= center
        if excess.max() <= 1e-10:
            return u
        self.constrained += 1
        weights = project(self.gram, excess)
        if weights is None:
            self.fallbacks += 1
            correction = fallback(self.matrix, excess, self.hard, self.penalty)
        else:
            correction = -(self.matrix.T @ weights)
        plan = u + p.inverse @ correction
        gap = self.matrix[: self.hard] @ correction + excess[: self.hard]
        if not np.isfinite(plan).all() or gap.max(initial=0) > 1e-7:
            raise ArithmeticError("预测输入违反幅值或力差约束")
        return plan

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入四状态和目标（位置、零倾角）元组，返回第一拍推力单元组（N）。"""
        x, v, theta, omega = vector(observation, 4)
        center, tilt = vector(target, 2)
        if tilt:
            raise ValueError("直立任务仅支持零倾角")
        self.plan = self.solve((x - center, v, theta, omega), center)
        self.previous = float(self.plan[0])
        return (self.previous,)
