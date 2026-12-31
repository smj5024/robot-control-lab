"""核验倒立摆的五路噪声配对、执行器时序、估计器输入和真值判定。"""

from __future__ import annotations

from dataclasses import replace
from math import radians

import pytest

from harness.feedback_cases import SENSOR_SIGMA, NoiseCase, noise_sample
from robot_control_lab.core import Vector


def test_gaussian_sequence() -> None:
    """无入参。核对网页生成的标准正态样本和无符号整数回绕，偏差过大则失败。"""
    assert noise_sample(42, 0) == pytest.approx(
        (
            -0.956162229437821,
            -0.273026104403985,
            -1.841627184204799,
            -1.14088206993486,
            -0.529433793538006,
        ),
        abs=1e-13,
    )
    # 不必先跑前四拍。种子最大值会在第一次加法时回绕到低 32 位。
    assert noise_sample(0xFFFFFFFF, 4) == pytest.approx(
        (
            0.139914373935386,
            -0.437543125743869,
            -0.026825186976371,
            0.016123671003313,
            1.841922350473832,
        ),
        abs=1e-13,
    )
    assert noise_sample(0, 1)[-1] == pytest.approx(0.767634063062376, abs=1e-13)
    for seed, index in [(-1, 0), (2**32, 0), (True, 0), (0, -1), (0, False)]:
        with pytest.raises(ValueError):
            noise_sample(seed, index)


def test_independent_channels_and_reset() -> None:
    """无入参。关闭任一路仍保持另一组抽样，复位后重放必须逐拍相同。"""
    both = NoiseCase(42, 0.0)
    for cfg in (both, replace(both, scale=0.0), replace(both, motor=0.0)):
        sim = cfg.make_sim()
        obs, target = sim.reset()
        assert obs == sim.measurement and target == (0.0, 0.0)
        steps = []
        for i in range(6):
            z = noise_sample(cfg.seed, i)
            residual = tuple(
                m - x for m, x in zip(sim.measurement, sim.state, strict=True)
            )
            expected = tuple(
                cfg.scale * v * s for v, s in zip(z[:4], SENSOR_SIGMA, strict=True)
            )
            assert residual == pytest.approx(expected, abs=1e-14)
            step = sim.step((0.0,))
            assert step.applied == pytest.approx((cfg.motor * z[4],))
            steps.append(step)
        assert sim.reset() == (obs, target)
        assert [sim.step((0.0,)) for _ in range(6)] == steps


class _Recorder:
    """记录估计器收到的测量和推力元组 calls，始终输出虚假的零状态。"""

    def __init__(self) -> None:
        """无入参。初始化输入记录，不返回值。"""
        self.calls: list[tuple[Vector, Vector | None]] = []

    def reset(self) -> None:
        """无入参。清空回合记录，不返回值。"""
        self.calls.clear()

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """记录测量 measurement 和可选上拍实加力 action，返回四维零元组。"""
        self.calls.append((measurement, action))
        return (0.0,) * 4


def test_estimator_reads_hardware_and_never_scores() -> None:
    """无入参。估计器只收到测量和实际电机力，即使估计为零，越界仍失败。"""
    recorder = _Recorder()
    sim = NoiseCase(42, 12, limit=3, slew=1).make_sim(recorder)
    obs, _ = sim.reset()
    assert recorder.calls == [(sim.measurement, None)]
    assert obs == (0.0,) * 4 and sim.measurement != sim.state
    step = sim.step((10.0,))
    assert step.applied == (1.0,) and sim.actuator.saturated
    assert recorder.calls[-1] == (sim.measurement, step.applied)
    assert step.observation == obs
    assert step.error == abs(step.state[2]) and sim.dwell == 0
    while not sim.done:
        step = sim.step((0.0,))
    assert step.terminated and not step.success
    sim.reset()
    assert recorder.calls == [(sim.measurement, None)]


def test_motor_order_and_pulse() -> None:
    """无入参。噪声在限幅和限差前加入，外力只在下标 30 至 33 作用于动力学。"""
    sim = NoiseCase(42, 0, limit=2, slew=1).make_sim()
    sim.reset()
    # 种子 42 首两拍电机误差均为负，先限再加会得到小于 1、2 N 的实加力。
    assert sim.step((3.0,)).applied == (1.0,)
    assert sim.step((3.0,)).applied == (2.0,)
    recorder = _Recorder()
    cfg = NoiseCase(42, 0, motor=0.0, pulse=2.4)
    sim = cfg.make_sim(recorder)
    sim.reset()
    for i in range(35):
        previous = sim.state
        step = sim.step((0.0,))
        pulse = 0.6 if 30 <= i < 34 else 0.0
        assert step.disturbance == pulse
        assert step.state == sim.plant.advance(previous, (0.0,), pulse)
        assert recorder.calls[-1] == (sim.measurement, (0.0,))


def test_zero_noise_matches_original() -> None:
    """无入参。关闭两类噪声后与同参数公共仿真器逐拍一致，质量和杆长单独设置。"""
    case = NoiseCase(42, -8, scale=0, motor=0, mass=1.15, length=0.85, slew=2)
    clean = case.clean()
    assert clean.trial.plant.scale == 1.15 and clean.trial.plant.length_scale == 0.85
    a, b = case.make_sim(), clean.make_sim()
    assert a.reset() == b.reset()
    assert a.state == (0.0, 0.0, radians(-8), 0.0)
    while not a.done:
        assert a.step((11.0,)) == b.step((11.0,))
    assert b.done


@pytest.mark.parametrize(
    "changes",
    (
        {"seed": -1},
        {"seed": 2**32},
        {"angle_deg": 91},
        {"motor": -0.01},
        {"scale": float("nan")},
        {"motor": float("inf")},
        {"limit": 0},
        {"mass": 0},
        {"length": -1},
        {"slew": 0},
        {"pulse": 4.1},
    ),
)
def test_invalid_parameters(changes: dict) -> None:
    """按 changes 字典替换非法工况参数，若运行前未拒绝则测试失败。"""
    with pytest.raises(ValueError):
        replace(NoiseCase(42, 0), **changes)


def test_nominal_sensor_calibration() -> None:
    """无入参。默认滤波器的标称标准差与独立仿真环境逐通道一致。"""
    pytest.importorskip("numpy")
    from robot_control_lab.cart_filter import SENSOR_SIGMA as filter_sigma

    assert filter_sigma == SENSOR_SIGMA
