"""倒立摆分阶段卡尔曼估计。仅按历史新息调整可信度，沿用原水平冲击检测。"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite, sqrt

import numpy as np

from .cart_filters import _predict_ekf
from .cart_mpc import AppliedEstimate
from .core import Vector
from .innovation import InnovationConfig
from .simulation import vector


@dataclass(frozen=True)
class PhaseConfig:
    """静稳过程方差倍率 quiet、测量方差学习率 learn 和退出确认拍数 dwell。

    shock 为受扰过程方差倍率，angle 和 rate 为两路角测量方差倍率。
    model 为执行增益的相对标准差，nonlinear 开启大动作的非线性均值预测。
    walk 为持续受力的拍间变化标准差（N），零表示关闭该模型。
    """

    quiet: float
    learn: float = 0.0
    dwell: int = 6
    shock: float = 1.0
    angle: float = 1.0
    rate: float = 1.0
    walk: float = 0.0
    model: float = 0.0
    nonlinear: bool = False

    def __post_init__(self) -> None:
        """无入参。拒绝非法协方差、更新速度与持续时间。"""
        if any(
            not isfinite(v) or v <= 0
            for v in (self.quiet, self.shock, self.angle, self.rate)
        ):
            raise ValueError("各方差倍率必须为正有限数")
        if (
            not 0 <= self.learn <= 0.25
            or not 0 <= self.walk <= 2
            or not 0 <= self.model <= 0.5
            or type(self.nonlinear) is not bool
            or type(self.dwell) is not int
            or not 1 <= self.dwell <= 30
        ):
            raise ValueError("学习率或确认拍数超出范围")


class PhaseEstimate(AppliedEstimate):
    """继承 a12。calm 记录连续平静拍数，scale 保存下一拍测量方差倍率。"""

    def __init__(self, base: InnovationConfig, options: PhaseConfig) -> None:
        """由原自适应配置 base 和分阶段参数 options 初始化，保留公用动力学。"""
        self.options = options
        super().__init__(base)
        self._nominal_q, self._nominal_r = self.noise.matrices(self.b[:, None])
        # 质量误差影响车与杆，杆长误差主要影响角量。两项独立的一阶近似。
        pole = self.b.copy()
        pole[:2] = 0.0
        self._gain_noise = np.outer(self.b, self.b) + np.outer(pole, pole)

    def reset(self) -> None:
        """无入参。恢复标称先验并清空上个回合的噪声和受扰记忆。"""
        if hasattr(self, "_nominal_r"):
            self._r = self._nominal_r
            self._q = self._nominal_q
        super().reset()
        self.scale = 1.0
        self.calm = 0
        self.load: tuple[float, float] | None = None

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四维测量 measurement 和上拍实加力 action（N），返回四维 SI 状态。"""
        if self._state is None or action is None:
            return super().update(measurement, action)
        action = vector(action, 1)
        measurement = vector(measurement, 4)
        cfg = self.options
        quiet = self.calm >= cfg.dwell
        self._q = self._nominal_q * (cfg.quiet if quiet else cfg.shock)
        if cfg.model:
            # 用已施加力放大预测协方差，静稳时沿用较小的倍率。
            self._q = self._q + (action[0] * cfg.model) ** 2 * self._gain_noise
        self._r = self._nominal_r * self.scale
        if quiet:
            self._r[2, 2] *= cfg.angle
            self._r[3, 3] *= cfg.rate
        # 本拍仍由原双模式滤波器即时识别冲击，额外的水平力过程方差不缩小。
        covariance = self.covariance
        if cfg.nonlinear and (abs(self._state[2]) > 0.025 or abs(action[0]) > 1.5):
            # 仅修正大动作时的先验均值。线性协方差、m33 的规划模型不改。
            # 平移测量使新息等于 y - f(x,u)，校正后再平移回原坐标。
            prediction, _ = _predict_ekf(self._state, action[0])
            offset = prediction - (self.a @ self._state + self.b * action[0])
            linear = super().update(tuple(np.asarray(measurement) - offset), action)
            self.prior = tuple(map(float, prediction))
            self._state = tuple(map(float, np.asarray(linear) + offset))
            state = self._state
        else:
            state = super().update(measurement, action)
        if cfg.walk:
            self._track_load(covariance)
            assert self._state is not None
            state = self._state
        disturbed = self.probability >= 0.1 or abs(self.z) >= 3
        self.calm = 0 if disturbed else min(cfg.dwell, self.calm + 1)
        if cfg.learn and not disturbed:
            assert self.prior is not None
            residual = np.asarray(measurement) - self.prior
            s = self.a @ covariance @ self.a.T + self._q + self._r
            # 扣除沿推力方向的标准化新息平方，只看另外三个自由度。
            # 跳过突发力，有限幅的递推只给下一次采样使用。
            energy = (float(residual @ np.linalg.solve(s, residual)) - self.z**2) / 3
            factor = 1 + cfg.learn * (min(5.0, max(0.0, energy)) - 1)
            self.scale = min(2.0, max(0.4, self.scale * factor))
        return state

    def _track_load(self, previous: np.ndarray) -> None:
        """按上拍后验协方差 previous（4×4）更新连续冲击的力均值与方差。"""
        p = self.probability
        if p < 0.9:
            self.load = None
            return
        # 新息沿推力方向投影。保持 a12 的模式概率，分支内才利用连续受力的历史。
        s = self.a @ previous @ self.a.T + self._q + self._r
        weighted = np.linalg.solve(s, self.b)
        info = float(self.b @ weighted)
        score = self.z * sqrt(info)
        var = 1 / (info + 1 / self.config.shock_std**2)
        mean = score * var
        old = self.load
        self.load = mean, var
        if old is None or old[0] * mean <= 0:
            return
        prior_var = old[1] + self.options.walk**2
        if abs(old[0] - score / info) > 3 * sqrt(prior_var + 1 / info):
            return
        # 近似随机游走。替换冲击分支的一阶、二阶矩，不二次融合原始测量。
        new_var = 1 / (info + 1 / prior_var)
        new_mean = new_var * (score + old[0] / prior_var)
        self.load = new_mean, new_var
        direction = self._r @ weighted
        assert self._state is not None
        self._state = tuple(
            map(float, np.asarray(self._state) + p * (new_mean - mean) * direction)
        )
        spread = p * (new_var - var) + p * (1 - p) * (new_mean**2 - mean**2)
        self.covariance += spread * np.outer(direction, direction)
