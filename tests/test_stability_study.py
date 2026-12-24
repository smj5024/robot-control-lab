"""复核原 90 拍、恢复分叉时序、相关样本分母与预警标签。"""

from __future__ import annotations

import json
from dataclasses import replace

import numpy as np
import pytest

from harness import brake_trials
from harness.brake_study import FREEZE
from harness.jitter_selection import design
from harness.stability_cases import plan, quiet
from harness.stability_stats import alarms, auc, original, paired, warning, window
from harness.stability_study import inputs
from harness.stability_trials import (
    END,
    MASKS,
    METHODS,
    OFF,
    WINDOW,
    Loop,
    run_case,
    starts,
)


def test_pairing() -> None:
    """无入参。验证开发镜像、配对噪声和激励方向，正式工况不可进入诊断。"""
    samples = plan()
    assert len(samples) == 480
    assert len({s.trial.case.seed for s in samples}) == len(samples)
    for a, b in zip(samples[::2], samples[1::2], strict=True):
        assert a.block == b.block
        assert a.trial.plant.initial == tuple(-x for x in b.trial.plant.initial)
        assert a.trial.case.pulse == -b.trial.case.pulse
        c = quiet(a)
        assert c.trial.case.noise == a.trial.case.noise == 0.0015
        assert c.trial.case.seed == a.trial.case.seed
        assert c.trial.case.pulse == 0
    changed = replace(a.trial, case=replace(a.trial.case, split="test"))
    with pytest.raises(ValueError, match="开发"):
        Loop(replace(a, trial=changed), "m33", inputs()[1])


def test_original_prefix() -> None:
    """无入参。与原冻结框架逐拍核对 90 拍，不得移动或重复施加外力。"""
    sample = plan()[0]
    params = json.loads(FREEZE.read_bytes())["parameters"]
    refs = brake_trials.compare(
        sample, params={k: params[k] for k in (*METHODS, "r22")}, guard=design()["g13"]
    )
    for ref in refs:
        name = ref["controller_id"]
        if name not in METHODS:
            continue
        row = run_case(sample, name, params)
        assert len(row["trace"]) == END + WINDOW
        assert not any(s["pulse"] for s in row["trace"][OFF:])
        for a, b in zip(row["trace"][:END], ref["trace"], strict=True):
            assert a["after"] == b["state_after"]
            assert a["measurement"] == b["measurement"]
            assert a["estimate"] == b["observation"]
            assert a["applied"] == b["applied"][0]
            assert a["stable"] == b["stable"]
            assert a["pulse"] == b["pulse"]
        assert (
            sum(s["path"] == "conflict" for s in row["trace"][:END])
            == ref["soft_misses"]
        )
        assert next(iter(row["starts"]), None) == ref["first_hold"]
        assert original(row)["success"] == (ref["status"] == "success")
        assert original(row)["sustained"] == ref["sustained"]


@pytest.mark.parametrize("name", ["m33", "b12"])
def test_fork(name: str) -> None:
    """输入方法名 name，验证复制后共用同一估计器、保留当拍、四通道随机流不漂移。"""
    sample = plan()[0]
    loop = Loop(sample, name, inputs()[1])
    for _ in range(END):
        loop.step()
    copies = {k: loop.fork(k) for k in MASKS}
    for branch, clone in copies.items():
        assert clone.control.observer is clone.sim.estimator is clone.obs
        assert clone.obs is not loop.obs
        assert clone.state == (loop.sim.state if branch == "sync" else loop.state)
        assert clone.obs.previous == loop.obs.previous
    first = loop.step()
    for branch, clone in copies.items():
        step = clone.step()
        if branch != "sync":
            assert step == first
        for i in MASKS[branch]:
            assert clone.sim.measurement[i] == clone.sim.state[i]
        assert loop.sim.sensor.random.getstate() == clone.sim.sensor.random.getstate()


def test_last_recovery() -> None:
    """无入参。外力前稳定不能带入计数，最后一拍才恢复仍须额外观察 45 拍。"""
    good = dict(stable=True, failed=False, outside=(False,) * 4, applied=0, delta=0)
    bad = good | dict(stable=False, outside=(False, True, False, False))
    trace = [good] * OFF + [bad] * (END - OFF - 8) + [good] * 8
    assert starts(trace) == [END]
    assert starts([good] * END)[0] == OFF + 8
    assert original(dict(trace=trace + [bad], starts=[END]))["sustained"] == 1
    assert window([good] * 44 + [bad])["hold45"] == 0
    assert window([good] * 45)["hold45"] == 1
    assert window([good] * 15 + [bad])["hold15"] == 1


def test_warning() -> None:
    """无入参。预警包含首次越线拍，剔除右侧不完整标签，单类样本留空。"""
    good = dict(
        stable=True,
        outside=(False,) * 4,
        scores=dict(speed=0, prediction=0.03, risk=0.04),
        minimum=0.04,
        path="planned",
    )
    bad = good | dict(
        stable=False,
        outside=(False, True, False, False),
        scores=dict(speed=0.03, prediction=0.051, risk=0.053),
    )
    trace = [good] * 4 + [bad, good]
    rows = alarms(trace, 1)
    assert len(rows) == 5
    assert warning(rows)["predicted_feasible"] == 1
    assert [s["event"] for s in alarms(trace, 4)] == [False, True, True]
    assert auc([1, 1], [True, False]) == 0.5
    assert auc([1], [False]) is None


def test_blocks() -> None:
    """无入参。检查镜像块整体重采样，空分母不作零成功率。"""
    indices = np.array([[0, 0], [1, 1], [0, 1]])
    good, bad = {"hold45": 1}, {"hold45": 0}
    left = [good, good, None, bad]
    right = [bad, bad, bad, good]
    result = paired(left, right, indices)
    assert result["n"] == 3
    assert result["hold45"]["diff"] == pytest.approx(1 / 3)
    assert paired(left, [None] * 4, indices) == {"n": 0}
