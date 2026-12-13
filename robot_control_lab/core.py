"""运动控制的量纲、物理对象和可替换的算法接口。"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from math import isfinite
from pathlib import Path
from typing import Protocol

Vector = tuple[float, ...]


@dataclass(frozen=True)
class Channel:
    """描述一个物理量。属性 name、unit 是名称和单位，low、high 是有限量程。"""

    name: str
    unit: str
    low: float
    high: float

    def __post_init__(self) -> None:
        """检查名称、单位与量程，非法配置抛出 ValueError。"""
        if not self.name.strip() or not self.unit.strip():
            raise ValueError("请填写信号名与单位")
        if not (isfinite(self.low) and isfinite(self.high) and self.low < self.high):
            raise ValueError("通道上下限必须有限并且递增")


class Controller(Protocol):
    """接收可见状态与目标，输出各执行器的请求值。"""

    def reset(self) -> None:
        """开始回合前清空控制器记忆。"""
        ...

    def act(self, observation: Vector, target: Vector) -> Vector:
        """按通道顺序输入观测和目标元组，返回请求动作元组。"""
        ...


class Plant(Protocol):
    """定义物理模型及其默认任务。dt 单位为秒，steps 为回合拍数。"""

    @property
    def dt(self) -> float:
        """返回控制周期（秒）。"""
        ...

    @property
    def steps(self) -> int:
        """返回每个回合的控制拍数。"""
        ...

    @property
    def initial(self) -> Vector:
        """返回起始状态向量。"""
        ...

    @property
    def states(self) -> tuple[Channel, ...]:
        """返回按顺序排列的状态通道。"""
        ...

    @property
    def targets(self) -> tuple[Channel, ...]:
        """返回目标通道。"""
        ...

    @property
    def actions(self) -> tuple[Channel, ...]:
        """返回每个执行器的动作通道。"""
        ...

    @property
    def tolerance(self) -> float:
        """返回主跟踪误差的允许范围。"""
        ...

    def reference(self, t: float) -> Vector:
        """根据时刻 t（秒）给出目标元组。"""
        ...

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """输入状态、执行量和标称扰动比例，返回下一拍状态。"""
        ...

    def failed(self, state: Vector) -> bool:
        """判断真实状态元组是否越过物理边界。"""
        ...

    def stable(self, state: Vector, target: Vector) -> bool:
        """判断状态与当拍目标是否满足全部稳定条件。"""
        ...

    def error(self, state: Vector, target: Vector) -> float:
        """返回真实状态与目标的非负主跟踪误差。"""
        ...


class Reference(Protocol):
    """在指定物理时刻产生目标信号。"""

    def __call__(self, t: float) -> Vector:
        """输入 t（秒），返回目标元组。"""
        ...


class Estimator(Protocol):
    """仅使用已收到的测量估算状态。"""

    def reset(self) -> None:
        """清空上一个回合的估计。"""
        ...

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入测量元组和上一拍实际动作元组，首拍 action 为空。返回估计元组。"""
        ...


class Task(Protocol):
    """指定目标精度和任务评价条件。"""

    @property
    def tolerance(self) -> float:
        """返回主跟踪误差的允许范围。"""
        ...

    def error(self, state: Vector, target: Vector) -> float:
        """按物理量计算状态与目标的误差。"""
        ...

    def stable(self, state: Vector, target: Vector) -> bool:
        """给定真实状态和目标，返回是否进入稳定区间。"""
        ...

    def failed(self, state: Vector) -> bool:
        """根据物理边界和输入的真实状态判断失败。"""
        ...


class Metric(Protocol):
    """计算任务自定义指标。"""

    def __call__(self, trace: list[dict]) -> Mapping[str, float | None]:
        """从已执行步骤列表计算指标名到数值的映射，缺测用 None。"""
        ...


class Trainer(Protocol):
    """训练器可从上一次完整保存的检查点恢复。"""

    def train(self, output: Path, steps: int, resume: bool = False) -> Path:
        """在 output 目录累计训练 steps 步，可选续训，返回策略文件路径。"""
        ...
