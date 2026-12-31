"""将 75 Hz 传感器的五次实测对齐到同一时刻，再以 15 Hz 更新卡尔曼估计。"""

from __future__ import annotations

from math import sqrt
from typing import cast

from harness.benchmarks import cartpole as plant

from .cart_filter import MIN_SCALE, CartKalman
from .core import Vector
from .models._common import rk4
from .simulation import vector


class DenseKalman(CartKalman):
    """高频采样前端。scale 为测量标准差倍数，pending 是本周期内已到达的读数。

    每拍有四次中间测量和一次控制时刻测量，仍每秒计算 15 次控制指令。
    """

    def __init__(self, scale: float = 1.0) -> None:
        """传入浮点数 scale，初始化五次独立实测的近似平均误差，无返回值。"""
        multiplier = vector((scale,), 1)[0]
        super().__init__(scale=multiplier / sqrt(5))
        self.bypass = multiplier < MIN_SCALE

    def reset(self) -> None:
        """无入参。丢弃上回合的所有测量和估计，无返回值。"""
        super().reset()
        self.pending: list[Vector] = []

    def sample(self, measurement: Vector) -> None:
        """顺序输入控制间隔内的四元组 measurement（SI），暂存到本拍，无返回值。"""
        if len(self.pending) >= 4:
            raise ValueError("每个控制间隔只有四次中间采样")
        self.pending.append(vector(measurement, 4))

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入当前测量 measurement（四元组）及上拍实加力 action（单元组 N）。

        返回当前时刻的四状态估计（SI）。首拍、丢帧或缺少回读时只用当前测量。
        """
        now = vector(measurement, 4)
        history, self.pending = self.pending, []
        if action is None or self.state is None or len(history) != 4 or self.bypass:
            value = super().update(now, None)
            # 首拍并无五份样本，不能将初始方差除以五。
            self.covariance *= 5
            return value

        force = vector(action, 1)[0]
        aligned = [now]
        for i, past in enumerate(history):
            # 距现在依次还差 4/75、3/75、2/75、1/75 秒。无需未来观测。
            aligned.append(
                rk4(
                    past,
                    (4 - i) / (5 * plant.CONTROL_HZ),
                    lambda x: plant._motion(cast(plant.State, x), force),
                )
            )
        # 忽略短时传播引入的小相关项，R/5 为近似。未知外力由后续新息修正。
        fused = tuple(sum(axis) / 5 for axis in zip(*aligned, strict=True))
        return super().update(fused, action)
