"""按网页教学实验的种子和物理单位，在公共倒立摆仿真器上重放配对噪声。"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, log, radians, sqrt, tau

from robot_control_lab.cases import Scenario
from robot_control_lab.core import Channel, Estimator, Vector
from robot_control_lab.simulation import Sensor, Simulator, Transition, vector

from .benchmarks.cartpole import TRACK_LIMIT
from .clean_cases import CleanCase, _Drive, _Track
from .servo_cases import Trial

# 车位、车速、杆角、角速度的标准差，依次为 m、m/s、rad、rad/s。
SENSOR_SIGMA = (0.002, 0.01, radians(0.15), radians(1.0))
_MASK = 0xFFFFFFFF
_STRIDE = 0x6D2B79F5


def _uniform(word: int) -> float:
    """输入 Mulberry32 的 32 位整数 word，返回开区间 (0, 1) 的浮点数。"""
    # 对齐 JavaScript 的 Math.imul 低 32 位和无符号右移。
    word &= _MASK
    x = ((word ^ (word >> 15)) * (word | 1)) & _MASK
    x ^= (x + (x ^ (x >> 7)) * (x | 61)) & _MASK
    return ((x ^ (x >> 14)) + 0.5) / (1 << 32)


def noise_sample(seed: int, index: int) -> Vector:
    """按无符号 32 位种子 seed 和从零起的拍号 index，返回五个标准正态样本。

    前四个按 SENSOR_SIGMA 的顺序排列，最后一个用于电机。均未乘标准差。
    """
    if type(seed) is not int or not 0 <= seed <= _MASK:
        raise ValueError("种子须为 32 位无符号整数")
    if type(index) is not int or index < 0:
        raise ValueError("拍号须为非负整数")
    # 每个高斯样本消耗两个均匀数。即使关闭某路，其他通道仍用同一序列。
    word = seed + index * 10 * _STRIDE
    samples = []
    for _ in range(5):
        u = _uniform(word + _STRIDE)
        word += 2 * _STRIDE
        samples.append(sqrt(-2 * log(u)) * cos(tau * _uniform(word)))
    return tuple(samples)


@dataclass(frozen=True)
class NoiseCase:
    """配对工况，seed 为整数种子，angle_deg 为初始摆角（度）。

    scale 是测量标准差倍率，motor 是电机误差标准差（N），pulse 是外力（N）。
    limit、slew 限制推力（N）和每拍力差（N），mass、length 是车重和杆长倍率。
    """

    seed: int
    angle_deg: float
    scale: float = 1.0
    motor: float = 0.15
    pulse: float = 0.0
    limit: float = 10.0
    slew: float = 20.0
    mass: float = 1.0
    length: float = 1.0

    def __post_init__(self) -> None:
        """无入参。检查种子、量程与物理参数，非法值抛出 ValueError。"""
        if type(self.seed) is not int or not 0 <= self.seed <= _MASK:
            raise ValueError("种子须为 32 位无符号整数")
        vector((self.angle_deg, self.pulse, self.scale, self.motor), 4)
        if abs(self.angle_deg) > 90 or abs(self.pulse) > 4:
            raise ValueError("初始摆角须在 ±90° 内，外力须在 ±4 N 内")
        if self.scale < 0 or self.motor < 0:
            raise ValueError("测量和电机的噪声强度不能为负")
        if min(vector((self.limit, self.slew, self.mass, self.length), 4)) <= 0:
            raise ValueError("推力、力差上限和车重、杆长倍率必须为正")

    def clean(self) -> CleanCase:
        """无入参。返回相同初态和物理规格的 CleanCase，供原有控制器工厂使用。"""
        # 公共仿真器在下标 30 至 33 施加外力，原模型每单位扰动对应 4 N。
        scenario = Scenario(
            "cartpole", self.seed, "noise", scale=self.mass, pulse=self.pulse / 4
        )
        plant = _Track(
            variant=0,
            state=(0.0, 0.0, radians(self.angle_deg), 0.0),
            scale=self.mass,
            length_scale=self.length,
            actions=(Channel("force", "N", -self.limit, self.limit),),
        )
        return CleanCase(
            f"feedback-{self.seed}",
            "noise",
            self.seed,
            Trial(scenario, plant),
            self.limit,
            self.slew,
            TRACK_LIMIT,
        )

    def make_sim(self, estimator: Estimator | None = None) -> Simulator:
        """传入可选估计器 estimator，返回独立仿真器。默认直接反馈测量。"""
        return _FeedbackSim(self, estimator)


class _Meter(Sensor):
    """四通道传感器。继承通道和工况设置，error 是以国际单位表示的本拍误差。"""

    error: Vector

    def read(self, state: Vector) -> Vector:
        """传入四维真值元组 state，返回叠加本拍测量误差的四维元组。"""
        return tuple(x + e for x, e in zip(state, self.error, strict=True))


class _FeedbackSim(Simulator):
    """增设测量和电机噪声。setup 保留工况，measurement 始终是估计前的读数。"""

    def __init__(self, setup: NoiseCase, estimator: Estimator | None) -> None:
        """传入工况 setup 和可选估计器 estimator，初始化物理模型与执行器。"""
        trial = setup.clean().trial
        super().__init__(trial.case, plant=trial.plant, estimator=estimator)
        self.setup = setup
        self.actuator = _Drive(self.plant.actions, setup.slew)
        self._meter = _Meter(self.plant.states, self.case)
        self._motor_error = 0.0

    def _sample(self, applied: Vector | None = None) -> tuple[Vector, Vector]:
        """传入上拍实加力元组 applied（首拍 None），返回观测与目标元组。"""
        # reset 会重建默认传感器。先换成逐轴标定的仪表，再沿用公共估计流程。
        self.sensor = self._meter
        *errors, motor = noise_sample(self.setup.seed, self.index)
        self._meter.error = tuple(
            self.setup.scale * sigma * e
            for sigma, e in zip(SENSOR_SIGMA, errors, strict=True)
        )
        self._motor_error = self.setup.motor * motor
        return super()._sample(applied)

    def step(self, action: Vector) -> Transition:
        """传入推力请求元组 action（N），返回包含实加力与真值评分的 Transition。"""
        # 误差进入限幅和限差之前，未知外力只进入动力学，不能混入推力回读。
        (request,) = vector(action, 1)
        return super().step((request + self._motor_error,))
