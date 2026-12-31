"""为高频倒立摆滤波器补充未知冲击处理，避免外力期间的时间平均偏差。"""

from __future__ import annotations

from .cart_filter import CartKalman
from .core import Vector
from .dense_filter import DenseKalman


class ImpactKalman(DenseKalman):
    """按新息选择五次对齐测量或单次测量。latest 表示本拍触发冲击处理。"""

    def __init__(self, scale: float = 1.0) -> None:
        """用传感器标准差倍率 scale 初始化两种测量协方差，无返回值。"""
        super().__init__(scale)
        self._single = CartKalman(scale)

    def reset(self) -> None:
        """无入参。清除本回合估计和触发标记，不返回值。"""
        super().reset()
        self.latest = False

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四状态测量 measurement（SI）和上拍推力 action（N 单元组）。

        返回当前四状态估计。只按可观测新息切换，无需知道冲击时刻或大小。
        """
        previous, covariance = self.state, self.covariance
        candidate = super().update(measurement, action)
        self.latest = self.boost
        if not self.latest:
            return candidate

        # 出现未知外力时，用电机力推算的中间读数不再可靠。
        # 丢弃平均值的试算，从同一份上拍后验重新校正，不重复累计本拍信息。
        single = self._single
        single.state, single.covariance = previous, covariance
        self.state = single.update(measurement, action)
        self.covariance, self.boost = single.covariance, single.boost
        return self.state
