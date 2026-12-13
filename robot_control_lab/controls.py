"""无外部依赖的信号处理、标量控制和残差控制。"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, isfinite, sin

from .core import Controller, Vector


def clamp(value: float, low: float, high: float) -> float:
    """把 value (float) 限在 low、high (float) 内，返回同单位的 float。"""
    if not all(map(isfinite, (value, low, high))) or low > high:
        raise ValueError("输入和上下限必须有限，且下限不能高于上限")
    return min(high, max(low, value))


def wrap_angle(angle: float) -> float:
    """把 angle (float，弧度) 折回 [-π, π]，返回等价角度 float。"""
    if not isfinite(angle):
        raise ValueError("角度必须有限")
    return atan2(sin(angle), cos(angle))


def ramp(t: float, start: float, end: float, duration: float) -> float:
    """给定时间 t、时长 duration (float，秒) 和起止值 start、end (float)。

    返回 float 线性插值，区间外保持端点值。
    """
    if not isfinite(duration) or duration <= 0 or not all(map(isfinite, (start, end))):
        raise ValueError("时长必须为正且端点必须有限")
    return start + (end - start) * clamp(t / duration, 0.0, 1.0)


@dataclass
class PID:
    """控制一个标量，误差为目标减实测。调用 update 返回控制请求。

    参数与属性：kp、ki、kd (float) 为各项增益，dt (float) 为采样秒数。
    limits (tuple[float, float] | None) 为输出范围，integral 为累计误差乘秒。
    """

    kp: float
    ki: float = 0.0
    kd: float = 0.0
    dt: float = 1.0
    limits: tuple[float, float] | None = None
    integral: float = field(default=0.0, init=False)
    _previous: float | None = field(default=None, init=False, repr=False)

    def __post_init__(self) -> None:
        """检查增益、周期和上下限，返回 None。"""
        if not all(map(isfinite, (self.kp, self.ki, self.kd, self.dt))) or self.dt <= 0:
            raise ValueError("增益和采样周期必须有限，周期必须为正")
        if self.limits is not None:
            low, high = self.limits
            if not isfinite(low) or not isfinite(high) or low >= high:
                raise ValueError("输出上限必须大于下限，且二者必须有限")

    def reset(self) -> None:
        """清零积分并丢弃前一拍误差，返回 None。"""
        self.integral = 0.0
        self._previous = None

    def update(
        self,
        error: float,
        derivative: float | None = None,
        feedforward: float = 0.0,
        *,
        limited: bool = True,
    ) -> float:
        """用 error (float) 和误差变化率 derivative (float | None，每秒) 更新。

        feedforward (float) 是额外前馈量。返回 float 控制量。limited (bool)
        为假时保留限幅前的请求，积分仍按执行器范围保护。
        """
        if not isfinite(error) or not isfinite(feedforward):
            raise ValueError("误差和前馈值必须有限")
        if derivative is None:
            derivative = (
                0.0 if self._previous is None else (error - self._previous) / self.dt
            )
        if not isfinite(derivative):
            raise ValueError("误差变化率必须有限")
        base = self.kp * error + self.kd * derivative + feedforward
        candidate = self.integral + error * self.dt if self.ki else 0.0
        request = base + self.ki * candidate
        if not isfinite(request):
            raise ValueError("控制器计算溢出")
        if self.limits is not None:
            low, high = self.limits
            # 仅拒绝让饱和更严重的积分，反向积分可帮助退出饱和。
            if (request > high and self.ki * error > 0) or (
                request < low and self.ki * error < 0
            ):
                candidate = self.integral
                request = base + self.ki * candidate
            if limited:
                request = clamp(request, low, high)
        self.integral = candidate
        self._previous = error
        return request

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入实测与目标 observation、target (单元素 tuple)，返回请求向量。"""
        (actual,) = observation
        (desired,) = target
        return (self.update(desired - actual, limited=False),)


def P(kp: float) -> PID:
    """用比例增益 kp (float) 构造并返回仅含比例项的 PID。"""
    return PID(kp)


def PI(
    kp: float, ki: float, dt: float, limits: tuple[float, float] | None = None
) -> PID:
    """传入增益 kp、ki、周期 dt (float，秒) 及上下限 limits (tuple | None)。

    返回带积分保护的 PID，微分增益为零。
    """
    return PID(kp, ki=ki, dt=dt, limits=limits)


def PD(kp: float, kd: float, dt: float) -> PID:
    """用 kp、kd (float) 和周期 dt (float，秒) 创建并返回无积分的 PID。"""
    return PID(kp, kd=kd, dt=dt)


@dataclass
class CascadePID:
    """串级控制，属性 outer、inner (PID) 分别是外环和内环，使用同一时钟。"""

    outer: PID
    inner: PID

    def __post_init__(self) -> None:
        """确认两个独立环路使用相同的采样周期，返回 None。"""
        if self.outer is self.inner or self.outer.dt != self.inner.dt:
            raise ValueError("串级 PID 需要两个独立且同周期的控制器")

    def reset(self) -> None:
        """清空两个环路的历史状态，返回 None。"""
        self.outer.reset()
        self.inner.reset()

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入 observation (外环量、内环量) 和 target (外环目标) 两个 tuple。

        返回单元素 tuple，内环请求交给执行器限幅。
        """
        outer_value, inner_value = observation
        (desired,) = target
        inner_target = self.outer.update(desired - outer_value)
        return (self.inner.update(inner_target - inner_value, limited=False),)


@dataclass
class LowPass:
    """一阶低通。属性 alpha (float，0 到 1 之间) 为本拍测量的权重。"""

    alpha: float
    _value: Vector | None = field(default=None, init=False, repr=False)

    def __post_init__(self) -> None:
        """检查低通权重在 (0, 1] 内，返回 None。"""
        if not 0.0 < self.alpha <= 1.0:
            raise ValueError("滤波权重需要大于 0 且不超过 1")

    def reset(self) -> None:
        """清除上一回合的估计值，返回 None。"""
        self._value = None

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入测量元组，忽略可选动作 action，返回同维度估计，首拍用原值。"""
        if not measurement or not all(map(isfinite, measurement)):
            raise ValueError("观测不能为空或包含非有限值")
        if self._value is None:
            self._value = tuple(measurement)
        else:
            self._value = tuple(
                old + self.alpha * (new - old)
                for old, new in zip(self._value, measurement, strict=True)
            )
        return self._value


@dataclass
class ResidualController:
    """叠加两个同单位控制器的请求。属性 base、residual (Controller) 分别为
    基础控制器和补偿策略，scale (float) 为补偿倍率。
    """

    base: Controller
    residual: Controller
    scale: float = 1.0

    def __post_init__(self) -> None:
        """检查两套控制器实例和补偿倍率，返回 None。"""
        if self.base is self.residual or not isfinite(self.scale):
            raise ValueError("请选择独立的控制器并设置有限的补偿倍率")

    def reset(self) -> None:
        """同时重置基础和补偿策略，返回 None。"""
        self.base.reset()
        self.residual.reset()

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入 observation、target (浮点数 tuple)，返回逐通道合成请求 tuple。"""
        base = self.base.act(observation, target)
        extra = self.residual.act(observation, target)
        return tuple(
            value + self.scale * delta for value, delta in zip(base, extra, strict=True)
        )
