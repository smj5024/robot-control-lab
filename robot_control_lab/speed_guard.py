"""保持原状态估计和 LQR 增益，在小车接近静止时限制噪声引起的推力修正。"""

from __future__ import annotations

from dataclasses import dataclass

from .core import Vector
from .innovation import InnovationConfig, InnovationKalman
from .regulators import MatrixLQR
from .simulation import vector


@dataclass(frozen=True)
class GuardConfig:
    """推力修正参数。attenuation 为削弱比例，speed 为预测车速软限值（m/s）。

    margin 是触发速度保护时的最大修正量（N），零表示仅削弱新息引起的力。
    preview 为真时，在靠近软限值处额外检查接下来四拍的恢复余量。
    """

    attenuation: float
    speed: float
    margin: float
    preview: bool = False

    def __post_init__(self) -> None:
        """无入参。拒绝越界和非有限参数。"""
        if type(self.preview) is not bool:
            raise ValueError("预测检查应为布尔值")
        if not 0 <= self.attenuation <= 0.5:
            raise ValueError("削弱比例应在 0 至 0.5 之间")
        if not 0 < self.speed <= 0.1 or not 0 <= self.margin <= 0.6:
            raise ValueError("车速软限值或修正量超出范围")


class FeedbackEstimate(InnovationKalman):
    """在 a12 更新时用上一拍实际推力计算校正前预测 prior，不改变估计值。"""

    def __init__(self, config: InnovationConfig) -> None:
        """输入自适应估计配置 config，使用其原有初值与递推。"""
        super().__init__(config)
        assert self._linear is not None
        self.a = self._linear.A
        self.b = self._linear.B[:, 0]

    def reset(self) -> None:
        """无入参。清除上回合状态和预测。"""
        super().reset()
        self.prior: Vector | None = None

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四维测量 measurement 和上拍实加力 action（N），返回原估计元组。"""
        if self._state is not None and action is not None:
            (force,) = vector(action, 1)
            self.prior = tuple(self.a @ self._state + self.b * force)
        return super().update(measurement, action)


class SpeedGuard:
    """在 LQR 输出后检查下一拍速度。base、observer 与 config 分别是原策略、
    同步估计器与修正参数。diagnostic 保存本拍原请求、校正引起的力和预测车速。
    """

    def __init__(
        self, base: MatrixLQR, observer: FeedbackEstimate, config: GuardConfig
    ) -> None:
        """输入冻结的 base、同一闭环的 observer 和修正设置 config。"""
        self.base = base
        self.observer = observer
        self.config = config
        self.reset()

    def reset(self) -> None:
        """无入参。清除控制记忆。估计器由公共仿真器另行复位。"""
        self.base.reset()
        self.diagnostic = (0.0, 0.0, 0.0)

    def _room(self, state: Vector, force: float, target: Vector) -> bool:
        """给定估计 state、候选力 force（N）和目标 target，返回能否平稳交回 LQR。"""
        obs = self.observer
        predicted = obs.a @ state + obs.b * force
        # 本拍减力可能让摆角增大，使后续需要更强推力。只用标称模型，
        # 在未来四拍假设恢复原 LQR，不访问下一拍测量和真实轨迹。
        for _ in range(4):
            (command,) = self.base.act(tuple(predicted), target)
            predicted = obs.a @ predicted + obs.b * command
            if abs(predicted[1]) >= 0.07 or abs(predicted[2]) >= 0.018:
                return False
        return True

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入四状态估计 observation 与位置和摆角目标 target，返回单元素推力（N）。"""
        (request,) = self.base.act(observation, target)
        obs, cfg = self.observer, self.config
        # 预测本拍原请求的速度后果，后续修正仅在远离饱和区时启用。
        b = float(obs.b[1])
        speed = float(obs.a[1] @ observation) + b * request
        delta = 0.0
        if obs.prior is not None:
            delta = request - self.base.act(obs.prior, target)[0]
        self.diagnostic = request, delta, speed
        x, v, theta, omega = observation
        if (
            obs.prior is None
            or obs.probability >= 0.1
            or abs(request) >= 0.8
            or abs(x - target[0]) >= 0.04
            or abs(v) >= 0.07
            or abs(theta) >= 0.018
            or abs(omega) >= 0.08
            or target[1] != 0.0
        ):
            return (request,)

        # 只削弱本次测量带来的校正。连续同向小推力仍可能让车速越线，
        # 因此将预测车速拉回软限值，所需修正过大时让原控制器接管。
        change = -cfg.attenuation * delta
        predicted = speed + b * change
        if cfg.margin and abs(predicted) > cfg.speed and abs(predicted) > abs(v):
            clipped = min(cfg.speed, max(-cfg.speed, predicted))
            change += (clipped - predicted) / b
            if abs(change) > cfg.margin:
                return (request,)
            if cfg.preview and not self._room(observation, request + change, target):
                return (request,)
        return (request + change,)
