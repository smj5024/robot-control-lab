"""倒立摆受扰确认与退回静稳档。只改变 a12 预测时用的过程协方差。"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

import numpy as np

from .cart_mpc import AppliedEstimate
from .core import Vector
from .innovation import InnovationConfig
from .simulation import vector


@dataclass(frozen=True)
class GateConfig:
    """cap 限制角速度附加方差的倍数，fade 为退出拍数，quiet 为静稳倍率。"""

    cap: float
    fade: int
    quiet: float = 0.12

    def __post_init__(self) -> None:
        """无入参。拒绝非法倍率和比静稳确认时间更长的过渡。"""
        if not 0 < self.quiet <= 1:
            raise ValueError("静稳倍率须大于零且至多为一")
        if not isfinite(self.cap) or not 0 <= self.cap <= 8:
            raise ValueError("角速度附加方差上限须在 0 到 8 倍之间")
        if type(self.fade) is not int or not 0 <= self.fade <= 6:
            raise ValueError("退出拍数须为 0 至 6 的整数")


class GatedEstimate(AppliedEstimate):
    """沿用 a12 的冲击检测。confirmed 记录上次预测是否确认持续受扰。

    extra 为该次实际追加的力方差系数（N²），scale 为基础过程方差倍率。
    calm 是更新后的连续平静拍数，剩余时间只用于下一次预测。
    """

    def __init__(self, base: InnovationConfig, options: GateConfig) -> None:
        """用原配置 base 和受扰设置 options 初始化 a12 及推力误差传播方向。"""
        super().__init__(base)
        self.options = options
        self._nominal = self._q.copy()
        # 与 k31 相同，执行增益误差影响四维，杆长误差只投影到两路角量。
        pole = self.b.copy()
        pole[:2] = 0.0
        self._gain = np.outer(self.b, self.b) + np.outer(pole, pole)
        self._limit = options.cap * self._nominal[3, 3] / self._gain[3, 3]

    def reset(self) -> None:
        """无入参。复位后验、确认历史和退档进度，避免串到下一回合。"""
        if hasattr(self, "_nominal"):
            self._q = self._nominal.copy()
        super().reset()
        self.calm = 0
        self.confirmed = False
        self.scale = 1.0
        self.extra = 0.0
        self._last_z = 0.0
        self._anchor = 0.0
        self._left = 0

    def _prepare(self, force: float) -> None:
        """根据上拍实加力 force（N）和已完成的两次更新设置本次预测方差。"""
        z = self.z if self.probability >= 0.8 else 0.0
        self.confirmed = self._last_z * z > 0
        self._last_z = z
        self.scale = self.options.quiet if self.calm >= 6 else 1.0
        if self.confirmed:
            self._left = self.options.fade
            self.extra = float(min((0.05 * force) ** 2, self._limit))
            self._anchor = self.extra
        elif self._left:
            # 固定最后一次确认时的方差。制动推力变大也不会让附加项反弹。
            self._left -= 1
            x = self._left / self.options.fade
            weight = x * x * (3 - 2 * x)
            self.extra = self._anchor * weight
        else:
            self.extra = 0.0
        self._q = self._nominal * self.scale + self.extra * self._gain

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四维测量 measurement 和上拍实加力 action（单元素 N，首拍空）。

        返回车位、车速、摆角和角速度的估计元组，采用 SI 单位。
        """
        if self._state is None or action is None:
            return super().update(measurement, action)
        measurement = vector(measurement, 4)
        action = vector(action, 1)
        self._prepare(action[0])
        # 首次冲击仍由 a12 当拍处理。更新后的概率绝不回填到本次预测。
        result = super().update(measurement, action)
        disturbed = self.probability >= 0.1 or abs(self.z) >= 3
        self.calm = 0 if disturbed else min(6, self.calm + 1)
        return result
