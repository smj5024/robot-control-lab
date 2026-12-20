"""用合成记录和开发组测量检查抖动诊断，不运行控制实验。"""

from dataclasses import replace
from math import sqrt
from random import Random

import pytest

from harness import jitter_probe as probe
from harness.estimation_cases import fixed_lqr
from harness.jitter_cases import plan
from robot_control_lab.innovation import InnovationConfig


def test_masks_keep_measurement_draws() -> None:
    """无入参。逐拍独立重建四路噪声，确认屏蔽任意通道都不改变随机序列。"""
    _, _, cfg = probe.baseline(fixed_lqr())
    assert cfg == InnovationConfig(0.005, 0.001, 0.65, 2.0)
    assert probe.MASKS == {
        "full": (),
        "x": (0,),
        "v": (1,),
        "theta": (2,),
        "omega": (3,),
        "pole": (2, 3),
        "all": (0, 1, 2, 3),
    }
    sample = next(s for s in plan("dev") if s.group == "noise15")
    case, plant = sample.trial.case, sample.trial.plant
    for axes in probe.MASKS.values():
        sim = probe.Probe(sample, cfg, axes)
        rng = Random(case.seed)
        sim.reset()
        first = sim.measurement
        for i in range(5):
            # 首拍由 reset 采样，随后喂入同一组合成状态，不推进模型。
            state = plant.initial if i == 0 else (i * 0.01, -0.1, 0.02, -0.03)
            measured = first if i == 0 else sim.sensor.read(state)
            for j, channel in enumerate(plant.states):
                noise = (channel.high - channel.low) * rng.gauss(0, case.noise)
                expected = state[j] if j in axes else state[j] + noise
                assert measured[j] == expected
            # 即使屏蔽所有通道，也必须抽完本拍噪声。
            assert sim.sensor.random.getstate() == rng.getstate()
        sim.reset()
        assert sim.measurement == first


def test_probe_rejects_holdout_and_other_groups() -> None:
    """无入参。从开发样本构造测试标签，核对拒绝保留组及非纯噪声组。"""
    cfg = InnovationConfig(0.005, 0.001, 0.65, 2.0)
    dev = plan("dev")
    sample = next(s for s in dev if s.group == "noise20")
    trial = replace(sample.trial, case=replace(sample.trial.case, split="test"))
    with pytest.raises(ValueError, match="开发组"):
        probe.Probe(replace(sample, trial=trial), cfg, (1,))
    for group in ("clean", "changed", "pulse"):
        with pytest.raises(ValueError, match="纯噪声"):
            probe.Probe(next(s for s in dev if s.group == group), cfg, (1,))


def test_jitter_windows_and_alignment() -> None:
    """无入参。核对末 30 拍实加力差与施力后车速，以及全程施力前估计误差。"""
    # 32 步故意让开头有大跳变。窗口只含入窗的 +3 N 和末尾的 -4 N。
    forces = [9, 1] + [4] * 29 + [0]
    speeds = [0.0, 0.3, -0.4, 0.03] + [0.0] * 28 + [-0.04]
    states = [(0.0, v, i * 0.001, -i * 0.01) for i, v in enumerate(speeds)]
    trace = []
    for i, force in enumerate(forces):
        _, _, angle, omega = states[i]
        # 两项估计误差仅出现在首尾，便于区分全程与末窗分母。
        angle += {0: 0.03, 31: -0.04}.get(i, 0.0)
        omega += {0: -0.12, 31: 0.05}.get(i, 0.0)
        trace.append(
            {
                "requested": (10.0,),
                "applied": (force,),
                "observation": (0.0, 0.0, angle, omega),
                "state_after": states[i + 1],
            }
        )
    result = probe.jitter({"initial_state": states[0], "trace": trace})
    assert result == pytest.approx(
        {
            "du_N": 5 / sqrt(30),
            "speed_m_s": 0.05 / sqrt(30),
            "theta_rad": 0.05 / sqrt(32),
            "omega_rad_s": 0.13 / sqrt(32),
        }
    )
    assert probe.jitter({"initial_state": states[0], "trace": trace[:1]})["du_N"] == 0
    with pytest.raises(ValueError):
        probe.jitter({"initial_state": states[0], "trace": []})


def test_first_crossing_force_window() -> None:
    """无入参。只取末 8 拍首个越线点，按施力后的车速判断含本拍的四拍净冲量。"""
    # 末窗从下标 4 开始。下标 3 超速应忽略，4 恰达上限，5 首次反向超速。
    speeds = [0.0] * 3 + [0.07, 0.05, -0.051, 0.09] + [0.0] * 5
    forces = [1.1, 1.1, 0.1, 0.1, 0.1, -0.6] + [1.1] * 6
    trace = [
        {"state_after": (0.0, v, 0.0, 0.0), "applied": (u,)}
        for v, u in zip(speeds, forces, strict=True)
    ]
    assert probe.crossings({"trace": trace}) == dict(over=1, same=0, impulse=1, small=1)

    # 改为正向超速。三拍推力同向，反向一拍恰达 0.77 N，合力却为负。
    trace[5]["state_after"] = (0.0, 0.051, 0.0, 0.0)
    trace[5]["applied"] = (-0.77,)
    assert probe.crossings({"trace": trace}) == dict(over=1, same=1, impulse=0, small=0)

    for i in (5, 6):
        trace[i]["state_after"] = (0.0, -0.05, 0.0, 0.0)
    assert probe.crossings({"trace": trace}) == dict(over=0, same=0, impulse=0, small=0)
