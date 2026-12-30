"""小型凸二次规划。硬限幅和硬力差同时生效，轨道使用可计价的预测余量。"""

from __future__ import annotations

import numpy as np
from scipy.optimize import minimize


def project(gram: np.ndarray, excess: np.ndarray) -> np.ndarray | None:
    """由对偶矩阵 gram、超量 excess 求非负乘子，退化时返回 None。"""
    # 逐项加入最严重的违规约束。只有同时满足可行性和互补条件才接受。
    active = np.zeros(len(excess), dtype=bool)
    multipliers = np.zeros_like(excess)
    gap = excess.copy()
    for _ in range(2 * len(excess)):
        index = int(gap.argmax())
        if gap[index] <= 1e-9:
            return multipliers
        if active[index]:
            return None
        active[index] = True
        while active.any():
            ids = np.flatnonzero(active)
            try:
                trial = np.linalg.solve(gram[ids[:, None], ids], excess[ids])
            except np.linalg.LinAlgError:
                return None
            if not np.all(np.isfinite(trial)):
                return None
            bad = trial <= 0
            if not bad.any():
                multipliers[ids] = trial
                break
            old = multipliers[ids[bad]]
            step = np.divide(
                old, old - trial[bad], out=np.zeros_like(old), where=old > 0
            )
            drop = ids[bad][step.argmin()]
            if drop == index and multipliers[drop] == 0:
                return None
            multipliers[ids] += step.min() * (trial - multipliers[ids])
            active[drop] = False
            multipliers[drop] = 0
        gap = excess - gram @ multipliers
        if np.max(np.abs(gap[active]), initial=0) > 1e-8:
            return None
    return None


def fallback(
    matrix: np.ndarray, excess: np.ndarray, hard: int, penalty: float
) -> np.ndarray:
    """退化时由白化矩阵、超量、硬约束行数及软权重求修正向量。"""
    # 显式引入轨道余量，以平方根权重缩放，使目标为欧氏距离的平方。
    size = len(excess) - hard
    augmented = np.pad(matrix, ((0, 0), (0, size)))
    if size:
        augmented[hard:, -size:] = -np.eye(size) / np.sqrt(penalty)
    result = minimize(
        lambda v: 0.5 * v @ v,
        np.zeros(augmented.shape[1]),
        jac=lambda v: v,
        constraints={
            "type": "ineq",
            "fun": lambda v: -excess - augmented @ v,
            "jac": lambda v: -augmented,
        },
        method="SLSQP",
        options={"maxiter": 250, "ftol": 1e-10},
    )
    if not result.success or (augmented @ result.x + excess).max() > 1e-7:
        raise ArithmeticError("约束规划未收敛")
    return np.asarray(result.x[: matrix.shape[1]])
