"""倒立摆历史诊断、单因素对照和训练快照保护。"""

from dataclasses import replace
from pathlib import Path

import pytest

from harness.benchmarks import cartpole as old
from robot_control_lab import noise_study
from robot_control_lab.cases import Scenario, build_cases
from robot_control_lab.inference import FrozenPolicy, Layout
from robot_control_lab.models import make_controller, make_plant
from robot_control_lab.noise_study import diagnose, setup, snapshots
from robot_control_lab.study import episode


def _case() -> Scenario:
    """返回开发集首个带噪工况，无参数。"""
    return next(c for c in build_cases("cartpole", "dev") if c.group == "noise")


def test_dwell_counts_physics_steps() -> None:
    """检查超限按物理步累计，观测噪声不直接改变真值，篡改计时会被拒绝。"""
    plant = old.CartPole()
    plant.reset((0.021, 0.0, 0.0, 0.0))
    trace: list[dict] = []
    row = {
        "initial_state": plant.snapshot(),
        "trace": trace,
        "status": "timeout",
        "controller_id": "unit",
        "seed": 0,
    }
    for _ in range(old.DURATION_S * old.CONTROL_HZ):
        plant.advance(0.0, ())
        trace.append(
            {
                "disturbance": [],
                "applied_action": 0.0,
                "requested_action": 0.0,
                "observation": plant.observe((-0.021, 0.0, 0.0, 0.0)),
                "state_after": plant.snapshot(),
            }
        )
    assert diagnose(row)["outside_steps"] == {
        "x": 375,
        "v": 0,
        "theta": 0,
        "omega": 0,
    }
    trace[30]["state_after"]["stable_dwell_s"] = 1.0
    with pytest.raises(ValueError, match="计时"):
        diagnose(row)


def test_single_factor() -> None:
    """验证偏置、两种延迟和杆长单独改变，不能引入训练或正式工况。"""
    case = _case()
    clean = replace(case, noise=0.0)
    assert setup(case, "bias").case == replace(clean, bias=0.0003)
    assert setup(case, "sensor_delay").case == replace(clean, sensor_delay=1)
    assert setup(case, "actuator_delay").case == replace(clean, actuator_delay=1)
    normal = setup(case, "clean")
    longer = setup(case, "length")
    assert normal.case == longer.case == clean
    assert normal.reset() == longer.reset()
    assert normal.step((0.0,)).state != longer.step((0.0,)).state
    for split in ("train", "test"):
        with pytest.raises(ValueError, match="开发集"):
            setup(replace(case, split=split), "raw")


def test_paired_measurements() -> None:
    """同种子同动作的测量序列应一致，滤波输出独立且重置后可复现。"""
    pytest.importorskip("scipy")
    case = _case()
    sims = [setup(case, m) for m in ("raw", "kalman", "lowpass")]
    first = [sim.reset() for sim in sims]
    responses = [sim.step((1.0,)) for sim in sims]
    assert len({sim.measurement for sim in sims}) == 1
    assert len({r.state for r in responses}) == 1
    assert len({r.observation for r in responses}) == 3
    assert [sim.reset() for sim in sims] == first
    assert [sim.step((1.0,)) for sim in sims] == responses


def test_pin_trial(monkeypatch: pytest.MonkeyPatch) -> None:
    """用 monkeypatch (pytest 替换工具) 验证同预算的其他快照也会被拒绝。"""
    plant = make_plant("cartpole")
    layout = Layout(plant.states, plant.targets, plant.actions)

    def stale(path: Path) -> FrozenPolicy:
        """由 path (Path) 返回名称相符、摘要变化的测试用冻结策略。"""
        task, method, seed = path.stem.split("-")
        return FrozenPolicy(task, method, int(seed), 4096, 4096, "changed", layout, ())

    monkeypatch.setattr(noise_study, "load_policy", stale)
    with pytest.raises(ValueError, match="六个快照"):
        snapshots(Path("offline"))


def test_alignment_and_failure() -> None:
    """确认估计误差使用控制前真值，有越界时只汇总全组计数。"""
    sim = setup(_case(), "clean")
    row = episode(sim, make_controller("cartpole", "lqr"), "lqr")
    stats = noise_study.development_stats([row])
    assert stats["counts"] == {"success": 1}
    assert stats["estimate_rmse_deg"] == 0
    assert stats["outside"] == {}
    assert noise_study.development_stats([row, {"status": "failure"}]) == {
        "counts": {"success": 1, "failure": 1}
    }
