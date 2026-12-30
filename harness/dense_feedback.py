"""从原倒立摆每拍 50 个真实物理子步中采集四个额外读数，保持控制频率不变。"""

from __future__ import annotations

from robot_control_lab.core import Estimator, Vector
from robot_control_lab.dense_filter import DenseKalman
from robot_control_lab.simulation import Simulator

from .benchmarks.cartpole import SUBSTEPS
from .clean_cases import _Track
from .feedback_cases import SENSOR_SIGMA, NoiseCase, _FeedbackSim, noise_sample

# 中间读数与控制时刻分开抽样，不改变原控制回合的五路噪声。
_INTERMEDIATE_SEED = 0xA511E9B3
_TAPS = (10, 20, 30, 40)


class _SamplingTrack(_Track):
    """复用原模型的质量、杆长和力通道。taps 保存当前完整控制拍的中间真值。"""

    taps: tuple[Vector, ...] = ()
    _record: list[Vector] | None = None

    def failed(self, state: Vector) -> bool:
        """在物理积分的每步检查点记录四状态 state，返回原越界判据的布尔值。"""
        # 原模型每个 RK4 子步后调用一次此方法。外部单独查询越界时不采样。
        if self._record is not None:
            self._record.append(state)
        return super().failed(state)

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """输入四状态 state、电机力 action（N 元组）和外力比例，返回末状态。"""
        self.taps = ()
        path: list[Vector] = []
        self._record = path
        try:
            end = super().advance(state, action, disturbance)
        finally:
            self._record = None
        # 首个越界子步即停止，丢弃本拍全部中间读数，不外推、不补帧。
        if not self.failed(end):
            if len(path) != SUBSTEPS or SUBSTEPS != 50:
                raise RuntimeError("每拍须有 50 个物理检查点，请核对积分和采样频率")
            self.taps = tuple(path[i - 1] for i in _TAPS)
        return end


class _DenseSim(_FeedbackSim):
    """保留 15 Hz 主采样和电机回读，track 只负责积分与采集 75 Hz 中间真值。"""

    def __init__(self, setup: NoiseCase, observer: DenseKalman) -> None:
        """输入工况 setup 和高频估计器 observer，初始化公共控制循环。"""
        super().__init__(setup, observer)
        self._observer = observer
        # 保留父类创建的独立评分对象，仍按原规则判定终止和稳定。
        self.track = _SamplingTrack(
            scale=setup.mass,
            length_scale=setup.length,
            state=self.plant.initial,
            actions=(self.plant.actions[0],),
        )
        self.plant = self.track

    def _sample(self, applied: Vector | None = None) -> tuple[Vector, Vector]:
        """按上拍实加力 applied（首拍 None）更新估计，返回四维观测与目标元组。"""
        if applied is None:
            self.track.taps = ()
        # 公共循环已将 index 加一。先按顺序交付刚结束的控制间隔内的测量，
        # 再用原传感器的整拍测量更新；真值、外力和噪声样本不传给估计器。
        seed = self.setup.seed ^ _INTERMEDIATE_SEED
        start = (self.index - 1) * len(_TAPS)
        for i, state in enumerate(self.track.taps, start):
            errors = noise_sample(seed, i)[:4]
            reading = tuple(
                x + self.setup.scale * sigma * error
                for x, sigma, error in zip(state, SENSOR_SIGMA, errors, strict=True)
            )
            self._observer.sample(reading)
        return super()._sample(applied)


class DenseCase(NoiseCase):
    """沿用 NoiseCase 的参数，仅为高频卡尔曼估计器增加四个中间测量。"""

    def make_sim(self, estimator: Estimator | None = None) -> Simulator:
        """传入估计器 estimator，返回采用对应采样频率的公共仿真器。"""
        if isinstance(estimator, DenseKalman) and self.scale:
            return _DenseSim(self, estimator)
        return super().make_sim(estimator)
