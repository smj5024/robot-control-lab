"""根据当拍新息，在小车平稳运动和突发水平力两种噪声假设之间调整估计。"""

from __future__ import annotations

from dataclasses import dataclass
from math import exp, isfinite, log, log1p, sqrt

from .core import Vector
from .kalman_noise import CartNoise, TunedKalman
from .simulation import vector


@dataclass(frozen=True)
class InnovationConfig:
    """新息滤波参数。平静力与额外冲击标准差用 N，另两项为每拍条件概率。

    quiet_force、shock_std 为浮点数。arrival 为平静转受扰概率，
    persistence 为受扰后继续受扰的概率。
    """

    quiet_force: float
    arrival: float
    persistence: float
    shock_std: float

    def __post_init__(self) -> None:
        """无入参。校验模型标准差和转移概率，无效时抛出异常。"""
        if not 0 < self.arrival < self.persistence < 1:
            raise ValueError("要求 0 < 突发概率 < 持续概率 < 1")
        if not isfinite(self.quiet_force) or self.quiet_force < 0:
            raise ValueError("平静力标准差必须非负且有限")
        if not isfinite(self.shock_std) or self.shock_std <= 0:
            raise ValueError("冲击标准差必须为正且有限")

    def quiet(self) -> CartNoise:
        """无入参。返回平静分支的 CartNoise，测量标准差按标称量程计算。"""
        return CartNoise(0.003, 0.009, self.quiet_force)


class InnovationKalman(TunedKalman):
    """倒立摆的双模式自适应 KF。config 保存噪声选择，probability 为受扰后验概率。

    z 为沿水平力方向的标准化新息，covariance 为合并两种后验后的协方差。
    """

    def __init__(self, config: InnovationConfig) -> None:
        """按配置 config 初始化平静模型和受扰时的附加过程方差。"""
        self.config = config
        super().__init__(config.quiet())

    def reset(self) -> None:
        """无入参。恢复平静初值并清除上回合的新息与模式记忆。"""
        super().reset()
        self.probability = 0.0
        self.z = 0.0

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四维测量 measurement 和上拍电机实加力 action（单元素元组，N）。

        首拍 action 为 None。返回位置、速度、摆角和角速度的估计元组，使用 SI 单位。
        """
        import numpy as np

        if self._state is None:
            return super().update(measurement, action)
        if action is None:
            raise ValueError("预测需要上拍实加力")
        measured = vector(measurement, 4)
        (force,) = vector(action, 1)
        assert self._linear is not None
        a, b = self._linear.A, self._linear.B[:, 0]

        # 两个假设共享同一上拍后验。先在平静假设下计算新息，外力方向是 B。
        predicted = a @ self._state + b * force
        prior = a @ self.covariance @ a.T + self._q
        innovation = np.asarray(measured) - predicted
        s0 = prior + self._r
        weighted = np.linalg.solve(s0, b)
        s = float(b @ weighted)
        t = float(innovation @ weighted)
        self.z = t / sqrt(s)

        # 受扰假设给 Q 增加 v B Bᵀ。秩一修正得到高斯似然比，
        # 加上模式转移先验。分正负计算，避免强冲击时指数上溢。
        cfg = self.config
        p = self.probability
        predicted_p = (1 - p) * cfg.arrival + p * cfg.persistence
        v = cfg.shock_std**2
        m = v / (1 + v * s)
        odds = log(predicted_p) - log1p(-predicted_p)
        odds += 0.5 * (m * t**2 - log1p(v * s))
        weight = exp(-abs(odds))
        p = (1 if odds >= 0 else weight) / (1 + weight)

        # 复用原线性 KF 的平静校正。受扰分支相对平静分支的均值差为
        # (I-K0)B m t，其中 (I-K0)B = R S0⁻¹ B。没有把测量校正两次。
        quiet = super().update(measured, (force,))
        direction = self._r @ weighted
        shift = m * t
        self._state = vector(tuple(np.asarray(quiet) + p * shift * direction), 4)
        # 合并协方差还需包含分支均值分歧，避免在无法判别外力时过于自信。
        spread = p * m + p * (1 - p) * shift**2
        self.covariance += spread * np.outer(direction, direction)
        self.probability = p
        return self._state
