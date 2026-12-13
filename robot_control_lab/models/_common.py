"""四种模型共用的小步积分与工况信息。"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from math import isfinite

from ..core import Vector


@dataclass(frozen=True)
class Experiment:
    """参数及属性 variant (int) 选择六条任务轨迹之一，scale (float) 为偏差倍率。"""

    variant: int = 0
    scale: float = 1.0

    def __post_init__(self) -> None:
        """检查样本编号和物理参数倍率，返回 None。"""
        if type(self.variant) is not int or not 0 <= self.variant < 6:
            raise ValueError("轨迹编号应为 0 到 5 的整数")
        if not isfinite(self.scale) or self.scale <= 0:
            raise ValueError("物理参数倍率必须为有限正数")


def rk4(state: Vector, dt: float, motion: Callable[[Vector], Vector]) -> Vector:
    """对 state (状态元组) 按 dt (float，秒) 积分一小步，返回新状态元组。

    motion (Callable) 给出本拍输入不变时各状态的时间导数。
    """

    def offset(slope: Vector, step: float) -> Vector:
        """用 slope (导数元组) 外推 step (float，秒)，返回中间状态元组。"""
        return tuple(x + step * dx for x, dx in zip(state, slope, strict=True))

    a = motion(state)
    b = motion(offset(a, dt / 2))
    c = motion(offset(b, dt / 2))
    d = motion(offset(c, dt))
    return tuple(
        x + dt * (da + 2 * db + 2 * dc + dd) / 6
        for x, da, db, dc, dd in zip(state, a, b, c, d, strict=True)
    )
