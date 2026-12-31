"""按当前估计和短期走势选择倒立摆 MPC 权重，共用原预测、约束与求解器。"""

from __future__ import annotations

from dataclasses import dataclass
from math import radians

import numpy as np

from .core import Vector
from .mpc import LinearMPC
from .simulation import vector


@dataclass(frozen=True)
class WeightSchedule:
    """nominal、calm、urgent 为同模型不同权重的 MPC，threshold 为切换阈值。

    forecast 把四个状态及上拍实加力映射为按容差归一的预测车位、车速。
    """

    nominal: LinearMPC
    calm: LinearMPC
    urgent: LinearMPC
    threshold: float
    forecast: np.ndarray

    def choose(self, observation: Vector, previous: float) -> LinearMPC:
        """用四状态估计 observation（SI）和上拍实加力 previous（N）选择 MPC。

        返回须用相同上拍实加力初始化的求解器，不在多个推力结果间做插值。
        """
        z = np.asarray(vector((*observation, previous), 5))
        limits = (0.06, 0.15, radians(2), radians(10), 1.2)
        if np.any(np.abs(z) > limits):
            return self.nominal
        if self.calm is self.urgent:
            return self.calm
        # 仅用标称模型的自由响应预估趋势。约束始终由最终选定的 MPC 完整处理。
        risk = float(np.max(np.abs(self.forecast @ z)))
        return self.urgent if risk >= self.threshold else self.calm


def forecast_map(a: np.ndarray, b: np.ndarray, free: np.ndarray) -> np.ndarray:
    """传入离散 A、单输入 B 向量与 12×5 自由控制矩阵，返回 17×5 预测矩阵。"""
    if a.shape != (4, 4) or b.shape != (4,) or free.shape != (12, 5):
        raise ValueError("需要四状态、单输入、十二拍的倒立摆模型")
    state = np.eye(4, 5)
    rows = []
    for i, gain in enumerate(free, 1):
        state = a @ state + np.outer(b, gain)
        rows.append(state[0] / 0.025)
        if 2 <= i <= 6:
            rows.append(state[1] / 0.05)
    return np.array(rows)
