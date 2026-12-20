"""倒立摆线性 KF 的固定噪声设计。与 LQR 的代价矩阵相互独立。"""

from __future__ import annotations

from dataclasses import astuple, dataclass
from math import isfinite
from typing import TYPE_CHECKING

from .cart_filters import DT, MEASUREMENT_STD, CartKalman

if TYPE_CHECKING:
    from numpy import ndarray


@dataclass(frozen=True)
class CartNoise:
    """线加速度、角加速度、水平力的标准差及后三路测量标准差倍率。

    前三项依次用 m/s²、rad/s²、N。后三项依次作用于车速、摆角、角速度。
    位置标准差固定，默认值恢复原 KF。所有输入为浮点数。
    """

    acceleration: float = 0.03
    angular: float = 0.09
    force: float = 0.0
    velocity_ratio: float = 1.0
    angle_ratio: float = 1.0
    omega_ratio: float = 1.0

    def __post_init__(self) -> None:
        """无入参。拒绝非有限标准差、负过程噪声和非正测量倍率。"""
        values = astuple(self)
        if not all(isfinite(x) for x in values):
            raise ValueError("噪声参数必须有限")
        if min(values[:3]) < 0 or min(values[3:]) <= 0:
            raise ValueError("过程标准差须非负，测量倍率须为正")

    def matrices(self, b: ndarray) -> tuple[ndarray, ndarray]:
        """输入标称离散推力列 b（4×1），返回固定 Q 和 R（各 4×4，SI 单位）。"""
        import numpy as np

        if b.shape != (4, 1) or not np.isfinite(b).all():
            raise ValueError("离散输入必须是有限的 4×1 列")
        g = np.array([[DT**2 / 2, 0], [DT, 0], [0, DT**2 / 2], [0, DT]])
        # 水平外力同时改变小车与摆杆。保留其方向和协方差，不能只加到对角线。
        q = g @ np.diag(np.square([self.acceleration, self.angular])) @ g.T
        q += self.force**2 * (b @ b.T)
        ratios = [1.0, self.velocity_ratio, self.angle_ratio, self.omega_ratio]
        r = np.diag(np.square(np.multiply(MEASUREMENT_STD, ratios)))
        return q, r


class TunedKalman(CartKalman):
    """固定协方差的线性 KF。noise 保存参数，covariance 保存当前后验协方差。"""

    def __init__(self, noise: CartNoise) -> None:
        """用 CartNoise 参数 noise 配置原 KF，沿用其预测、校正和首拍规则。"""
        super().__init__()
        assert self._linear is not None
        self.noise = noise
        self._q, self._r = noise.matrices(self._linear.B)
        self.reset()  # 新的 P0 必须跟随新的 R。
