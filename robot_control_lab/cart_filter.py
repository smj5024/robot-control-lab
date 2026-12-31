"""倒立摆四状态卡尔曼反馈。用实加力预测，沿未知水平力方向判断是否受扰。"""

from __future__ import annotations

from functools import lru_cache
from math import isfinite, radians
from typing import cast

import numpy as np
from numpy.typing import NDArray

from harness.benchmarks import cartpole as plant

from .core import Vector
from .linear import StateSpace
from .models._common import rk4
from .simulation import vector

# 顺序为车位、车速、摆角、角速度，内部单位为 m、m/s、rad、rad/s。
SENSOR_SIGMA = (0.002, 0.01, radians(0.15), radians(1.0))
DEFAULT_FORCE_STD = 0.08
# 小于此倍率时，秩一过程协方差会淹没测量方差。保留实测误差，跳过求解。
MIN_SCALE = 1e-4
Matrix = NDArray[np.float64]


@lru_cache(maxsize=1)
def _model() -> tuple[Matrix, Matrix]:
    """无入参。返回直立点离散 A（4×4）、每牛推力的状态增量 B（4 向量）。"""
    a, b = plant.linear_model()
    system = StateSpace(a, tuple((v,) for v in b)).discrete(1 / plant.CONTROL_HZ)
    return system.A, system.B[:, 0]


class CartKalman:
    """为三种控制器估计四状态。state、covariance 保存本拍后验，boost 标记受扰。

    scale 是传感器标准差倍数，force_std 是未建模水平力的标准差（N）。
    gate 为新息门限（标准差倍数），传 None 关闭自适应校正。
    """

    def __init__(
        self,
        scale: float = 1.0,
        force_std: float = DEFAULT_FORCE_STD,
        gate: float | None = 4.0,
    ) -> None:
        """用浮点数 scale、force_std（N）和可选浮点数 gate 初始化，无返回值。"""
        scale, force_std = vector((scale, force_std), 2)
        if min(scale, force_std) < 0:
            raise ValueError("标准差及其倍数必须非负")
        if gate is not None and vector((gate,), 1)[0] <= 0:
            raise ValueError("受扰门限必须为正")
        self.scale = scale
        self.bypass = scale < MIN_SCALE
        self.gate = gate
        self._a, self._b = _model()
        self._direction = np.outer(self._b, self._b)
        # 已回读上拍电机力，Q 只描述回读之外的过程误差，避免重复加入电机噪声。
        self._q = force_std**2 * self._direction
        self._r = np.diag(np.square(np.asarray(SENSOR_SIGMA) * scale))
        self.reset()

    def reset(self) -> None:
        """无入参。清除旧回合，首拍用测量初始化且协方差取 R，无返回值。"""
        self.state: Vector | None = None
        self.covariance = self._r.copy()
        self.boost = False

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四元测量 measurement（SI）和上拍力 action（单元组 N），返回估计元组。

        首拍或缺少实加力时用当前测量重新初始化。测量倍率小于 1e-4 时直通。
        """
        z = vector(measurement, 4)
        force = None if action is None else vector(action, 1)[0]
        self.boost = False
        if self.state is None or force is None or self.bypass:
            self.state = z
            self.covariance = self._r.copy()
            return z

        # 均值按标称非线性方程预测一拍。协方差只用直立点的固定线性化。
        prior = rk4(
            self.state,
            1 / plant.CONTROL_HZ,
            lambda x: plant._motion(cast(plant.State, x), force),
        )
        p = self._a @ self.covariance @ self._a.T + self._q
        residual = np.subtract(z, prior)
        if self.gate is not None:
            # 用新息协方差加权，检查沿 B 方向的偏差能否由未知水平力解释。
            # 只给该方向增加不确定度，不把冲击真值、时刻或噪声样本传给控制器。
            weights = np.linalg.solve(p + self._r, self._b)
            score = float(weights @ residual)
            info = float(weights @ self._b)
            if score * score > self.gate**2 * info:
                variance = max(0.0, (score / info) ** 2 - 1 / info)
                p = p + variance * self._direction
                self.boost = True

        # H 为单位阵。Joseph 更新在低噪声下也保留协方差的对称性和非负性。
        k = np.linalg.solve(p + self._r, p.T).T
        estimate = np.add(prior, k @ residual)
        left = np.eye(4) - k
        post = left @ p @ left.T + k @ self._r @ k.T
        self.covariance = (post + post.T) / 2
        self.state = tuple(map(float, estimate))
        if not all(map(isfinite, self.state)):
            raise ArithmeticError("状态估计出现非有限值")
        return self.state
