"""公共控制周期。传感、限幅和物理步进对训练与评测采用相同顺序。"""

from __future__ import annotations

import random
from collections import deque
from dataclasses import dataclass
from math import ceil, isfinite
from numbers import Real

from .cases import Scenario
from .core import Channel, Estimator, Plant, Reference, Task, Vector


def vector(values: Vector, size: int) -> Vector:
    """检查长度 size 和每项的有限性，返回浮点元组。"""
    if len(values) != size or any(
        isinstance(v, bool) or not isinstance(v, Real) or not isfinite(v)
        for v in values
    ):
        raise ValueError(f"需要 {size} 个有限实数")
    return tuple(map(float, values))


class Actuator:
    """各通道先限幅再延迟。channels 为动作通道，delay 为整数拍数。"""

    def __init__(
        self, channels: tuple[Channel, ...], delay: int = 0, trim: Vector | None = None
    ) -> None:
        """按通道及延迟拍数初始化。trim 为各通道的配平值元组，缺省取近零值。"""
        if not channels or type(delay) is not int or delay < 0:
            raise ValueError("需至少一个动作通道，延时为非负整数")
        self.channels = channels
        self.delay = delay
        self.trim = (
            vector(trim, len(channels))
            if trim is not None
            else tuple(min(c.high, max(c.low, 0.0)) for c in channels)
        )
        if any(
            not c.low <= x <= c.high for c, x in zip(channels, self.trim, strict=True)
        ):
            raise ValueError("配平动作超出量程")
        self.reset()

    def reset(self) -> None:
        """清空延迟队列并重置饱和标记。"""
        self._queue = deque([self.trim] * self.delay)
        self.saturated = False

    def apply(self, request: Vector) -> Vector:
        """输入各轴请求值元组，返回此拍实际施加的值。"""
        values = vector(request, len(self.channels))
        limited = tuple(
            min(c.high, max(c.low, x))
            for c, x in zip(self.channels, values, strict=True)
        )
        self.saturated = limited != values
        self._queue.append(limited)
        return self._queue.popleft()


class Sensor:
    """按量程比例加噪声与偏置。case 控制种子、延时和噪声强度。"""

    def __init__(self, channels: tuple[Channel, ...], case: Scenario) -> None:
        """输入状态通道和单次试验设置，独立初始化随机源。"""
        self.channels = channels
        self.case = case
        self.random = random.Random(case.seed)
        self._queue: deque[Vector] = deque()

    def read(self, state: Vector) -> Vector:
        """输入真实状态，返回延迟测量值，启动期保持第一次采样。"""
        measured = tuple(
            x
            + (c.high - c.low)
            * (self.case.bias + self.random.gauss(0, self.case.noise))
            for c, x in zip(self.channels, state, strict=True)
        )
        if not self._queue:
            self._queue.extend([measured] * self.case.sensor_delay)
        self._queue.append(measured)
        return self._queue.popleft()


@dataclass(frozen=True)
class Transition:
    """一拍后的真值、观测、目标、执行值、扰动与任务判定。"""

    state: Vector
    observation: Vector
    target: Vector
    applied: Vector
    disturbance: float
    error: float
    terminated: bool
    truncated: bool
    success: bool


class Simulator:
    """单回合仿真。plant 为动力学，task 为判定规则，可单独传入估计器和目标。"""

    def __init__(
        self,
        case: Scenario,
        *,
        plant: Plant | None = None,
        task: Task | None = None,
        reference: Reference | None = None,
        estimator: Estimator | None = None,
    ) -> None:
        """输入工况及可替换组件。缺省目标和判据由模型提供。"""
        if plant is None:
            from .models import make_plant

            plant = make_plant(case.task, case.variant, case.scale)
        if not isfinite(plant.dt) or plant.dt <= 0 or plant.steps < 1:
            raise ValueError("仿真周期和拍数须为正")
        for channels in (plant.states, plant.targets, plant.actions):
            if not channels or len({c.name for c in channels}) != len(channels):
                raise ValueError("通道不能为空或重名")
        self.plant = plant
        self.case = case
        self.task = task if task is not None else plant
        self.reference = reference if reference is not None else plant.reference
        self.estimator = estimator
        self.actuator = Actuator(
            plant.actions, case.actuator_delay, getattr(plant, "trim", None)
        )
        self.done = True

    def _sample(self, applied: Vector | None = None) -> tuple[Vector, Vector]:
        """按照当前时刻采样，返回状态估计和目标，不向控制器传入真值。"""
        self.measurement = self.sensor.read(self.state)
        obs = self.measurement
        if self.estimator is not None:
            obs = self.estimator.update(obs, applied)
        target = self.reference(self.index * self.plant.dt)
        return vector(obs, len(self.plant.states)), vector(
            target, len(self.plant.targets)
        )

    def reset(self) -> tuple[Vector, Vector]:
        """重建工况随机源，返回首拍观测、目标两个元组。"""
        self.state = vector(self.plant.initial, len(self.plant.states))
        self.sensor = Sensor(self.plant.states, self.case)
        self.actuator.reset()
        if self.estimator is not None:
            self.estimator.reset()
        self.index = 0
        self.dwell = 0
        self.done = False
        return self._sample()

    def step(self, action: Vector) -> Transition:
        """输入各执行器请求向量，返回下一拍信息，区分物理失败和时间截止。"""
        if self.done:
            raise RuntimeError("请在新回合开始前调用 reset()")
        n = self.plant.steps
        pulse = (
            self.case.pulse if n // 3 <= self.index < n // 3 + max(1, n // 20) else 0.0
        )
        applied = self.actuator.apply(action)
        state = self.plant.advance(self.state, applied, pulse)
        self.state = vector(state, len(self.plant.states))
        self.index += 1
        obs, target = self._sample(applied)
        error = self.task.error(self.state, target)
        if not isfinite(error) or error < 0:
            raise ValueError("跟踪误差必须是非负有限数")
        self.dwell = self.dwell + 1 if self.task.stable(self.state, target) else 0
        failed = self.task.failed(self.state)
        truncated = self.index == n and not failed
        self.done = failed or truncated
        return Transition(
            self.state,
            obs,
            target,
            applied,
            pulse,
            error,
            failed,
            truncated,
            truncated and self.dwell >= ceil(0.5 / self.plant.dt),
        )
