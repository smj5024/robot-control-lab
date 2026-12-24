"""倒立摆的两类独立对照。原 m33 只去推力偏差限制，线性 MPC 优化整段动作。"""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from math import isfinite

import numpy as np
from scipy.linalg import solve_discrete_are

from .cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from .core import Vector
from .regulators import MatrixLQR
from .simulation import vector


class ReleasedMPC(CartMPC):
    """复用原规划器。cfg 取消推力偏差限制，仍沿用 m33 的小偏差限速范围。"""

    def __init__(
        self, base: MatrixLQR, observer: AppliedEstimate, cfg: MPCConfig
    ) -> None:
        """由原反馈 base、共用估计器 observer 和 m33 参数 cfg 构造单项对照。"""
        if not cfg.margin:
            raise ValueError("原配置必须包含推力偏差限制")
        super().__init__(base, observer, replace(cfg, margin=0.0))

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入四维估计 observation 和位置、摆角目标 target，返回一维推力（N）。"""
        misses = self.soft_misses
        command = super().act(observation, target)
        if not self.active:
            return command
        x, v, tilt, rate = observation
        error = x - target[0]
        raw = self.base.act(observation, target)[0]
        if (
            abs(error) < 0.04
            and abs(v) < 0.07
            and abs(tilt) < 0.018
            and abs(rate) < 0.08
            and abs(raw) < 0.8
        ):
            return command
        # 原实现把跳过限速也写在 margin 分支内。此处还原该分支，不重复更新能量。
        self.soft_misses = misses
        plan = self.plan
        if self.noisy is not None and self.energy > self.cfg.switch_N**2:
            plan = self.noisy
        previous = self.observer.previous
        assert previous is not None
        initial = np.array([error, v, tilt, rate, previous])
        limit = np.full(3, float(self.cfg.limit))
        change = plan.solve(initial, -limit, limit)
        return (float(previous + change[0]),)


@dataclass(frozen=True)
class LinearConfig:
    """独立 MPC 的步数 horizon、位置权重 position 和相邻力差权重 slew。

    speed_cost 和 travel_cost 分别惩罚超出速度带和位置带的平方，均按 SI 数值。
    """

    horizon: int
    position: float
    slew: float
    speed_cost: float
    travel_cost: float

    def __post_init__(self) -> None:
        """无入参。杜绝负代价、布尔值、无限值与不支持的规划长度。"""
        if type(self.horizon) is not int or not 2 <= self.horizon <= 24:
            raise ValueError("预测步数须在 2 至 24 之间")
        values = (self.position, self.slew, self.speed_cost, self.travel_cost)
        if any(
            type(v) not in (int, float) or not isfinite(v) or v <= 0 for v in values
        ):
            raise ValueError("代价权重必须是有限正数")


def _multipliers(matrix: np.ndarray, excess: np.ndarray) -> np.ndarray:
    """解非负二次规划。输入对偶矩阵 matrix 和越限向量 excess，返回约束乘子。"""
    # 快速同时加入违反的约束。满足互补条件才返回，避免把一次裁剪当作解。
    active = excess > 0
    values = np.zeros_like(excess)
    n = excess.size // 2
    for _ in range(7):
        ids = np.flatnonzero(active)
        values.fill(0)
        values[ids] = np.linalg.solve(matrix[ids[:, None], ids], excess[ids])
        gap: np.ndarray = excess - matrix @ values
        if values.min() >= -1e-10 and gap.max() <= 1e-9:
            return values
        active = (values > 0) | (gap > 1e-9)
        if np.any(active[:n] & active[n:]):
            break

    # 快速迭代切换约束时，改从零乘子逐个加入，并在负乘子出现前退回边界。
    values.fill(0)
    active[:] = False
    for _ in range(6 * excess.size):
        gap = excess - matrix @ values
        gap[active] = -np.inf
        if gap.max() <= 1e-9:
            return values
        active[gap.argmax()] = True
        while active.any():
            ids = np.flatnonzero(active)
            trial = np.linalg.solve(matrix[ids[:, None], ids], excess[ids])
            if trial.min() > 0:
                values[ids] = trial
                break
            bad = trial <= 0
            old = values[ids[bad]]
            direction = old - trial[bad]
            step = np.divide(
                old, direction, out=np.zeros_like(old), where=direction > 0
            )
            drop = ids[bad][step.argmin()]
            values[ids] += step.min() * (trial - values[ids])
            values[drop] = 0
            active[drop] = False
    raise ArithmeticError("规划未达到互补条件")


class Horizon:
    """预计算整段预测。response 映射自由变量，nominal 映射五维初值。

    每拍依次排列推力、车位和车速。dual 为带两侧约束的对偶二次项。
    """

    def __init__(self, a: np.ndarray, b: np.ndarray, cfg: LinearConfig) -> None:
        """从离散状态矩阵 a（4×4）、推力列 b（4 维）和权重 cfg 构建规划。"""
        # 增广状态为四状态和上拍推力，输入为推力增量。代价为状态、力及力差平方。
        transition = np.eye(5)
        transition[:4, :4] = a
        transition[:4, 4] = b
        drive = transition[:, 4].copy()
        weights = np.diag([cfg.position, 0.1, 600.0, 0.01, 1.0])
        terminal = solve_discrete_are(transition, drive[:, None], weights, [[cfg.slew]])
        scale = float(cfg.slew + drive @ terminal @ drive)
        gain = drive @ terminal @ transition / scale
        # 配方后目标为 scale 乘自由变量平方和，外加位置、速度带的越限代价。
        # 闭环坐标只改善长时域的数值条件，每拍仍有一个独立的推力决策。
        closed = transition - np.outer(drive, gain)
        mapping = np.eye(5, 5 + cfg.horizon)
        rows = []
        for i in range(cfg.horizon):
            mapping = closed @ mapping
            mapping[:, 5 + i] += drive
            rows.append(mapping[[4, 0, 1]])
        model = np.vstack(rows)
        self.nominal = model[:, :5]
        self.response = model[:, 5:]
        self.bounds = np.tile([10.0, 0.02, 0.05], cfg.horizon)
        signed = np.vstack((self.response, -self.response))
        self.dual = signed @ signed.T
        # 消去两侧非负松弛变量。推力是硬限制，不加松弛。
        self.dual.flat[:: len(self.dual) + 1] += np.tile(
            [0.0, scale / cfg.travel_cost, scale / cfg.speed_cost], 2 * cfg.horizon
        )
        self.terminal = terminal

    def solve(self, state: np.ndarray, limited: bool) -> np.ndarray:
        """按初值 state（五维）与限差标志 limited 返回逐拍推力（N）。"""
        nominal = self.nominal @ state
        excess = np.concatenate((nominal - self.bounds, -nominal - self.bounds))
        n = nominal.size
        if limited:
            excess[0] = max(excess[0], nominal[0] - state[4] - 0.9)
            excess[n] = max(excess[n], state[4] - nominal[0] - 0.9)
        if excess.max() <= 0:
            return nominal[::3]
        multipliers = _multipliers(self.dual, excess)
        change = self.response.T @ (multipliers[n:] - multipliers[:n])
        return nominal[::3] + self.response[::3] @ change


@lru_cache(maxsize=32)
def _plan(a: tuple, b: tuple, options: LinearConfig) -> Horizon:
    """以矩阵行元组 a、推力列元组 b 和配置 options 缓存只读预测矩阵。"""
    return Horizon(np.asarray(a), np.asarray(b), options)


class LinearMPC:
    """独立倒立摆 MPC。observer 提供模型和实加力，plan 为整段规划，limited 标记限差。"""

    def __init__(self, observer: AppliedEstimate, options: LinearConfig) -> None:
        """用共用估计器 observer 与规划配置 options 初始化，不接收基准控制器。"""
        self.observer = observer
        self.plan = _plan(tuple(map(tuple, observer.a)), tuple(observer.b), options)
        self.reset()

    def reset(self) -> None:
        """无入参。清除本回合的限差标记。估计器由仿真器复位。"""
        self.limited = False

    def act(self, observation: Vector, target: Vector) -> Vector:
        """由四维估计 observation 和位置、零摆角参考 target 返回首拍推力元组（N）。"""
        x, v, theta, omega = vector(observation, 4)
        center, tilt = vector(target, 2)
        if tilt != 0:
            raise ValueError("仅支持直立目标")
        prev = self.observer.previous
        state = np.array([x - center, v, theta, omega, prev or 0.0])
        # 静稳区按上拍真实推力限制首拍增量。大偏差和受扰期仍由 MPC 扶杆。
        self.limited = (
            prev is not None
            and abs(prev) <= 1.5
            and self.observer.probability < 0.1
            and abs(x - center) <= 0.10
            and abs(v) <= 0.15
            and abs(theta) <= 0.04
            and abs(omega) <= 0.21
        )
        action = self.plan.solve(state, self.limited)
        if not np.isfinite(action).all() or np.max(np.abs(action)) > 10 + 1e-7:
            raise ArithmeticError("预测推力超限")
        return (float(np.clip(action[0], -10.0, 10.0)),)
