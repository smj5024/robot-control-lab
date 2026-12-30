"""倒立摆局部 MPC。规划三拍推力增量，随后用冻结 LQR 预测回中。"""

from __future__ import annotations

from dataclasses import dataclass
from itertools import product
from math import isfinite

import numpy as np

from .core import Vector
from .regulators import MatrixLQR
from .speed_guard import FeedbackEstimate


@dataclass(frozen=True)
class MPCConfig:
    """浮点参数。slew 为力差代价，limit 为每拍最大变化量（N）。

    position、velocity 为归一化位置和速度权重。noisy 非零时为高噪声力差代价。
    switch_N 为切换高噪声代价的力均方根阈值（N）。
    margin 非零时限制当拍偏离原反馈的力（N），只在小偏差下限速。
    speed 是下一拍期望速度上界（m/s），达不到时先满足推力增量限制。
    """

    slew: float
    limit: float
    position: float = 1.0
    velocity: float = 1.0
    noisy: float = 0.0
    speed: float = 0.044
    margin: float = 0.0
    switch_N: float = 0.25

    def __post_init__(self) -> None:
        """无入参。拒绝非有限量、非正权重和超出局部执行器余量的限制。"""
        for value in (
            self.slew,
            self.limit,
            self.position,
            self.velocity,
            self.speed,
            self.switch_N,
        ):
            if not isfinite(value) or value <= 0:
                raise ValueError("权重、推力差限值和目标速度必须为正有限数")
        if not isfinite(self.margin) or not 0 <= self.margin <= 0.5:
            raise ValueError("原反馈推力余量须在 0 至 0.5 N 内")
        if self.limit > 1 or not isfinite(self.noisy) or self.noisy < 0:
            raise ValueError("每拍最多变化 1 N，高噪声代价不能为负")


class AppliedEstimate(FeedbackEstimate):
    """沿用 a12 的配置和递推，previous 仅记录电机已施加的上一拍推力。"""

    def reset(self) -> None:
        """无入参。清除滤波及实加推力记录。"""
        super().reset()
        self.previous: float | None = None

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四维测量 measurement 和上拍实加力 action（N），返回四状态估计。"""
        result = super().update(measurement, action)
        self.previous = None if action is None else action[0]
        return result


class MovePlan:
    """三维盒约束二次规划。h 与 cross 分别为力差海森矩阵和状态交叉项。"""

    def __init__(
        self, obs: AppliedEstimate, base: MatrixLQR, cfg: MPCConfig, slew: float
    ) -> None:
        """由估计器 obs 的模型、反馈 base、参数 cfg 和力差权重 slew 构造代价。"""
        # 前五列为当前四状态与上一拍力，末三列为三次待求的推力增量。
        basis = np.eye(8)
        state = basis[:4]
        force = basis[4]
        weights = np.sqrt([cfg.position, cfg.velocity, 1, 1])
        scale = weights / np.array([0.02, 0.05, np.pi / 180, np.pi / 36])
        cost = []
        for i in range(24):
            old = force
            if i < 3:
                force = old + basis[5 + i]
            else:
                force = -np.asarray(base.gain) @ state
            # 连同转回原反馈的第一拍计入代价，避免把突变推到规划区间之外。
            cost.append(np.sqrt(slew) * (force - old))
            state = obs.a @ state + np.outer(obs.b, force)
            cost.extend(scale[:, None] * state)
        matrix = np.asarray(cost)
        gram = matrix.T @ matrix
        self.h = gram[5:, 5:]
        self.cross = gram[5:, :5]
        self.free = -np.linalg.solve(self.h, self.cross)

        # 逐个变量可位于下界、无约束或上界。预存 27 个面的自由变量解。
        self.faces = np.asarray(list(product((-1, 0, 1), repeat=3)))
        inverses = []
        for face in self.faces:
            sub = np.eye(3)[:, face == 0]
            inverses.append(sub @ np.linalg.solve(sub.T @ self.h @ sub, sub.T))
        self.inverses = np.asarray(inverses)

    def solve(self, initial: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
        """输入五维 initial 和三拍力差上下界 lo、hi（N），返回最优力差数组。"""
        if np.any(lo > hi):
            raise ValueError("推力增量上下界矛盾")
        unconstrained = self.free @ initial
        if np.all((lo <= unconstrained) & (unconstrained <= hi)):
            return unconstrained
        # 枚举约束面后，在所有可行的面内极小值中取最优。角点始终可行。
        grad = self.cross @ initial
        fixed = np.where(self.faces < 0, lo, np.where(self.faces > 0, hi, 0.0))
        rhs = fixed @ self.h + grad
        moves = fixed - (self.inverses @ rhs[:, :, None])[:, :, 0]
        valid = np.all((moves >= lo) & (moves <= hi), axis=1)
        losses = np.sum(moves * (moves @ self.h + 2 * grad), axis=1)
        return moves[np.argmin(np.where(valid, losses, np.inf))]


class CartMPC:
    """回中用滚动 MPC。observer 与仿真共用，base 是原反馈，cfg 保存规划设置。"""

    def __init__(
        self, base: MatrixLQR, observer: AppliedEstimate, cfg: MPCConfig
    ) -> None:
        """由原 LQR base、记录实加力的 observer 和参数 cfg 初始化两档规划。"""
        self.base = base
        self.observer = observer
        self.cfg = cfg
        self.plan = MovePlan(observer, base, cfg, cfg.slew)
        self.noisy = MovePlan(observer, base, cfg, cfg.noisy) if cfg.noisy else None
        self.reset()

    def reset(self) -> None:
        """无入参。清空上回合噪声记忆与规划计数，不修改已采样的滤波器。"""
        self.base.reset()
        self.energy = 0.0
        self.active = False
        self.soft_misses = 0

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入四状态估计 observation 和位置、角度目标 target，返回单拍力（N）。"""
        obs, cfg = self.observer, self.cfg
        raw = self.base.act(observation, target)
        self.active = False
        previous = obs.previous
        if previous is None or obs.prior is None:
            return raw
        x, v, tilt, rate = observation
        x -= target[0]
        # 突发外力、扶杆大动作和大偏差优先交给 LQR。此模式不套用局部力差限制。
        if (
            target[1] != 0
            or obs.probability >= 0.1
            or abs(previous) > 1.5
            or abs(raw[0]) > 1.5
            or abs(x) > 0.10
            or abs(v) > 0.15
            or abs(tilt) > 0.04
            or abs(rate) > 0.21
        ):
            return raw
        self.active = True
        plan = self.plan
        if self.noisy is not None:
            # 只看当前测量更新对反馈力的影响，避免读取场景噪声档位。
            change = raw[0] - self.base.act(obs.prior, target)[0]
            self.energy = 0.90 * self.energy + 0.10 * min(change**2, 0.36)
            if self.energy > cfg.switch_N**2:
                plan = self.noisy

        # |上拍力| ≤ 1.5 N，三次增量各 ≤ 1 N，所以三拍都在 ±10 N 内。
        initial = np.array([x, v, tilt, rate, previous])
        lo = np.full(3, -float(cfg.limit))
        hi = -lo
        b = obs.b[1]
        speed = obs.a[1] @ initial[:4] + b * previous
        if cfg.margin:
            # 过大的修正会妨碍扶杆。优先保证力差有界，速度目标退让。
            center = raw[0] - previous
            lo[0] = max(lo[0], center - cfg.margin)
            hi[0] = min(hi[0], center + cfg.margin)
            if lo[0] > hi[0]:
                lo[0] = hi[0] = np.clip(center, -cfg.limit, cfg.limit)
            if (
                abs(x) >= 0.04
                or abs(v) >= 0.07
                or abs(tilt) >= 0.018
                or abs(rate) >= 0.08
                or abs(raw[0]) >= 0.8
            ):
                return (float(previous + plan.solve(initial, lo, hi)[0]),)
        # 第一拍仅防止速度继续恶化。若不能兼顾，保留硬力差限制。
        bound = max(cfg.speed, abs(v))
        lower = max(lo[0], (-bound - speed) / b)
        upper = min(hi[0], (bound - speed) / b)
        if lower <= upper:
            lo[0], hi[0] = lower, upper
        else:
            self.soft_misses += 1
        moves = plan.solve(initial, lo, hi)
        return (float(previous + moves[0]),)
