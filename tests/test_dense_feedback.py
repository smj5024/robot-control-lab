"""检查 75 Hz 物理采样、15 Hz 电机回读、噪声配对和中途越界处理。"""

from __future__ import annotations

from dataclasses import replace

import pytest

from harness.benchmarks.cartpole import _rk4
from harness.feedback_cases import SENSOR_SIGMA, NoiseCase, noise_sample
from robot_control_lab.core import Vector

pytest.importorskip("numpy")
pytest.importorskip("scipy")


def test_true_physics_samples() -> None:
    """无入参。按 750 Hz 独立积分，核对中间真值、测量顺序、估计和复位。"""
    from harness.dense_feedback import _DenseSim
    from robot_control_lab.dense_filter import DenseKalman

    class Recorder(DenseKalman):
        """在高频滤波器同一实现上，用 calls 保留收到的中间读数和控制测量。"""

        def reset(self) -> None:
            """无入参。清空输入记录和估计状态，无返回值。"""
            super().reset()
            self.calls: list[tuple[str, Vector, Vector | None]] = []

        def sample(self, measurement: Vector) -> None:
            """在本拍暂存前记录四通道测量 measurement，不返回值。"""
            self.calls.append(("sample", measurement, None))
            super().sample(measurement)

        def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
            """记录本拍测量 measurement 和可选上拍电机力 action，返回估计元组。"""
            self.calls.append(("update", measurement, action))
            return super().update(measurement, action)

    case = NoiseCase(42, 12, scale=1.25, limit=3.0, slew=1.0)
    observer = Recorder(scale=case.scale)
    sim = _DenseSim(case, observer)
    initial = sim.reset()
    assert observer.calls == [("update", sim.measurement, None)]
    baseline = case.make_sim()
    baseline.reset()
    state = tuple(sim.state)
    for i in range(3):
        step = sim.step((8.0,))
        regular = baseline.step((8.0,))
        assert regular.state == step.state and regular.applied == step.applied
        assert regular.observation == sim.measurement
        assert len(observer.calls) == 1 + 5 * (i + 1)
        assert observer.calls[-1] == ("update", sim.measurement, step.applied)
        for j in range(5):
            for _ in range(10):
                state = _rk4((state[0], state[1], state[2], state[3]), step.applied[0])
            if j == 4:
                assert state == step.state
                continue
            assert sim.track.taps[j] == state
            z = noise_sample(case.seed ^ 0xA511E9B3, 4 * i + j)
            expected = tuple(
                x + case.scale * s * e
                for x, s, e in zip(state, SENSOR_SIGMA, z[:4], strict=True)
            )
            assert observer.calls[1 + 5 * i + j] == ("sample", expected, None)
    assert sim.reset() == initial
    assert sim.track.taps == () and observer.calls == [
        ("update", sim.measurement, None)
    ]


def test_model_mismatch_and_external_force() -> None:
    """无入参。偏差模型与四拍外力下，原采样和密集采样的物理状态完全相同。"""
    from harness.dense_feedback import _DenseSim
    from robot_control_lab.dense_filter import DenseKalman

    case = NoiseCase(70, 0, motor=0, pulse=-2.4, mass=0.91, length=1.14)
    baseline = case.make_sim()
    sim = _DenseSim(case, DenseKalman())
    assert baseline.reset() == sim.reset()
    for i in range(35):
        original = baseline.step((0.0,))
        actual = sim.step((0.0,))
        assert actual.state == original.state
        assert actual.disturbance == (-0.6 if 30 <= i < 34 else 0.0)
        assert actual.applied == original.applied == (0.0,)
        assert baseline.measurement == sim.measurement
        assert len(sim.track.taps) == 4
        if i == 30:
            assert sim.track.taps[0][1] < 0


def test_early_exit_discards_incomplete_batch() -> None:
    """无入参。跨过轨道边界后不外推，未到控制周期末尾的读数整拍弃用。"""
    from harness.dense_feedback import _DenseSim
    from robot_control_lab.dense_filter import DenseKalman

    case = NoiseCase(42, 0, motor=0)
    observer = DenseKalman()
    regular = case.make_sim()
    sim = _DenseSim(case, observer)
    sim.reset()
    regular.reset()
    sim.step((0.0,))
    regular.step((0.0,))
    assert len(sim.track.taps) == 4
    regular.state = sim.state = (2.399, 0.03, 0.0, 0.0)
    step = sim.step((0.0,))
    assert step.terminated and not step.success
    assert step.state == regular.step((0.0,)).state
    assert sim.track.taps == () and observer.pending == []
    assert step.observation == sim.measurement
    with pytest.raises(RuntimeError):
        sim.step((0.0,))


@pytest.mark.parametrize("method", ["pid", "lqr", "mpc"])
def test_control_timing_and_bypass(method: str) -> None:
    """按控制器名 method 核对首拍、外力因果关系、轨迹格式和理想反馈旁路。"""
    from harness.feedback_study import policies, simulate, simulate_fast

    case = NoiseCase(42, 10)
    spec = policies()[method]
    ideal = replace(case, scale=0)
    assert simulate_fast(ideal, spec) == simulate(ideal, spec, None)
    row, trace = simulate_fast(case, spec)
    assert row["status"] in ("success", "timeout")
    assert len(trace) == 90 and all(len(frame) == 18 for frame in trace)
    assert trace[0][4:8] == trace[0][8:12]
    assert trace[0][:4] != trace[0][8:12]
    _, hit = simulate_fast(replace(case, pulse=2.4), spec)
    assert hit[:30] == trace[:30]
    assert hit[30][:14] == trace[30][:14]
    assert hit[30][14:] != trace[30][14:]
