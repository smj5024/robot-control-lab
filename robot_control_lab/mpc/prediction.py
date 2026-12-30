"""以绝对输入为决策量，把离散系统和二次代价压缩到预测时域。"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

import numpy as np
from numpy.typing import NDArray
from scipy.linalg import solve_discrete_are

from ..linear import StateSpace


@dataclass(frozen=True)
class Tuning:
    """horizon 为拍数，q 为各状态平方权重，r、slew_cost 为输入和增量权重。"""

    horizon: int
    q: tuple[float, ...]
    r: float = 1.0
    slew_cost: float = 0.0

    def __post_init__(self) -> None:
        """无入参。校验时域、有限性和代价正定条件，不返回数值。"""
        if type(self.horizon) is not int or self.horizon < 1 or not self.q:
            raise ValueError("需正整数预测时域和非空状态权重")
        for w in (*self.q, self.r, self.slew_cost):
            if isinstance(w, bool) or not isfinite(w) or w < 0:
                raise ValueError("二次项权重必须是非负有限数")
        if self.r == 0:
            raise ValueError("绝对输入权重必须为正")


class Prediction:
    """单输入离散模型。free 映射初值到最优序列，inverse 用于约束修正。"""

    def __init__(self, system: StateSpace, tuning: Tuning) -> None:
        """用离散系统 system 和权重 tuning 建立预测矩阵，无返回值。"""
        a, b = system.A, system.B
        nx, n = len(a), tuning.horizon
        if system.dt is None or b.shape != (nx, 1) or len(tuning.q) != nx:
            raise ValueError("需要单输入离散系统且 Q 与状态数一致")
        q = np.diag(tuning.q)
        # P 对应无增量代价的无限时域尾段。S 仅在显式规划的 N 步内生效。
        self.terminal = solve_discrete_are(a, b, q, [[tuning.r]])
        identity = np.eye(n)
        self.diff = identity - np.eye(n, k=-1)
        self.first = identity[:, 0]
        # 预测 x1..xN；x0 与决策无关。最后一拍只计 P，不再重复计 Q。
        state = np.eye(nx)
        response: NDArray[np.float64] = np.zeros((nx, n))
        effect, initial = [], []
        self.position = np.empty((n, n))
        self.offset = np.empty((n, nx))
        for i in range(n):
            state = a @ state
            response = a @ response
            response[:, i] += b[:, 0]
            self.position[i] = response[0]
            self.offset[i] = state[0]
            weight = self.terminal if i == n - 1 else q
            values, axes = np.linalg.eigh(weight)
            root = np.sqrt(np.maximum(0.0, values))[:, None] * axes.T
            effect.append(root @ response)
            initial.append(root @ state)
        # 对堆叠残差做 QR 分解，避免不稳定系统直接构造正规方程放大误差。
        slope = np.sqrt(tuning.slew_cost)
        matrix = np.vstack([*effect, np.sqrt(tuning.r) * identity, slope * self.diff])
        rhs = np.zeros((len(matrix), nx + 1))
        rhs[: n * nx, :nx] = -np.vstack(initial)
        rhs[-n, nx] = slope
        orthogonal, upper = np.linalg.qr(matrix, mode="reduced")
        self.free = np.linalg.solve(upper, orthogonal.T @ rhs)
        self.inverse = np.linalg.solve(upper, identity)
