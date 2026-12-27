"""检查无噪声对照的样本隔离、执行器边界、外力时刻与物理终止。"""

from __future__ import annotations

from itertools import chain

import pytest

from harness.clean_cases import GROUPS, CleanCase, plan


def _one(group: str) -> CleanCase:
    """按组名 group (str) 返回第一个快速检查工况。"""
    return next(item for item in plan("smoke") if item.group == group)


def test_distinct_batches_and_mirrors() -> None:
    """无入参。检查批次互斥、强度相同和初态反向，失败抛出断言。"""
    samples = [plan(split) for split in ("smoke", "dev", "validation")]
    assert [len(batch) for batch in samples] == [20, 160, 640]
    assert samples[1][:20] == plan("dev", blocks=1)
    assert [x.group for x in samples[0][::2]] == list(GROUPS)
    all_cases = tuple(chain.from_iterable(samples))
    assert len({x.key for x in all_cases}) == len(all_cases)
    assert len({x.trial.case.seed for x in all_cases}) == len(all_cases)
    assert len({x.trial.plant.initial for x in all_cases}) == len(all_cases)
    for a, b in zip(all_cases[::2], all_cases[1::2], strict=True):
        assert a.block == b.block and a.group == b.group
        assert (a.limit, a.slew, a.rail) == (b.limit, b.slew, b.rail)
        left, right = a.trial.plant, b.trial.plant
        assert left.initial == tuple(-v for v in right.initial)
        assert (left.scale, left.length_scale) == (right.scale, right.length_scale)
        assert a.trial.case.pulse == -b.trial.case.pulse
        assert (left.scale != 1) == (a.group == "mass")
        assert (left.length_scale != 1) == (a.group == "length")
    for item in all_cases:
        case = item.trial.case
        assert case.split == "dev"
        assert not (case.noise or case.bias or case.sensor_delay or case.actuator_delay)
        assert all(value > 0 for value in (item.limit, item.slew, item.rail))


def test_no_unregistered_cases() -> None:
    """无入参。拒绝正式集标签、非整数量和超预算的镜像块数。"""
    for name, count in (("test", 1), ("dev", False), ("dev", 0), ("dev", 9)):
        with pytest.raises(ValueError):
            plan(name, count)


def test_shared_physical_limits() -> None:
    """无入参。验证首拍从零限差、实加力反馈以及重置清零。"""
    force = _one("force")
    sim = force.make_sim()
    obs, _ = sim.reset()
    assert sim.estimator is None and obs == sim.state
    result = sim.step((-12.0,))
    assert result.applied == (-force.limit,) and sim.actuator.saturated
    assert result.state == result.observation
    assert result.state == sim.plant.advance(obs, result.applied, 0.0)

    item = _one("slew")
    sim = item.make_sim()
    sim.reset()
    assert sim.step((9.0,)).applied == (item.slew,)
    assert sim.step((8.0,)).applied == (2 * item.slew,)
    assert sim.step((-7.0,)).applied == (item.slew,)
    sim.reset()
    assert sim.step((-7.0,)).applied == (-item.slew,)


def test_rail_exit_and_pulse() -> None:
    """无入参。检查窄轨子步越界立即终止，未知外力仅在第 31 至 34 拍施加。"""
    item = _one("rail")
    sim = item.make_sim()
    sim.reset()
    sim.state = (item.rail - 0.0001, 0.75, 0.0, 0.0)
    step = sim.step((0.0,))
    assert step.terminated and item.rail < step.state[0] < item.rail + 0.002

    pulse = _one("pulse").make_sim()
    pulse.reset()
    pulse.index = 29
    wave = [pulse.step((0.0,)).disturbance for _ in range(6)]
    assert wave == [0.0, *([pulse.case.pulse] * 4), 0.0]
    assert 1.4 <= abs(4.0 * pulse.case.pulse) <= 3.8
