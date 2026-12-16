"""登记实验的工况和执行回归，保护正式评分输入。"""

import json
from dataclasses import asdict
from pathlib import Path

import pytest

from robot_control_lab.cases import SPLITS, TASKS, Scenario, build_cases
from robot_control_lab.inference import Layout, digest
from robot_control_lab.models import defaults, make_controller, make_plant, methods
from robot_control_lab.models.rover import Rover
from robot_control_lab.simulation import Simulator


def registration() -> dict:
    """汇集每个模型的量程、初值、目标轨迹摘要、工况和控制参数字典。"""
    result = {}
    for task in TASKS:
        plant = make_plant(task)
        n = plant.steps
        paths = [make_plant(task, i) for i in range(6)]
        references = []
        for obj in paths:
            # 不同平台的三角函数实现尾数有差异，仅在登记摘要里规整。
            targets = [
                [round(v, 10) + 0.0 for v in obj.reference(i * obj.dt)]
                for i in range(n + 1)
            ]
            references.append(
                {
                    "start": targets[0],
                    "end": targets[-1],
                    "sha256": digest({"targets": targets}),
                }
            )
        result[task] = {
            "layout": asdict(Layout(plant.states, plant.targets, plant.actions)),
            "initial": [p.initial for p in paths],
            "dt": plant.dt,
            "steps": n,
            "tolerance": plant.tolerance,
            "pulse_steps": [n // 3, n // 3 + max(1, n // 20)],
            "baseline": {m: defaults(task, m) for m in methods(task)},
            "cases": {
                part: digest({"cases": [asdict(c) for c in build_cases(task, part)]})
                for part in SPLITS
            },
            "references": references,
        }
    return json.loads(json.dumps(result))


def test_preregistered_conditions() -> None:
    """重建工况定义和逐时刻参考量，防止调整后悄悄改变对照条件。"""
    root = Path(__file__).resolve().parents[1]
    frozen = root / "configs/lab-v2.2.json"
    assert registration() == json.loads(frozen.read_text(encoding="utf8"))
    seeds = set()
    for task in TASKS:
        for split in SPLITS:
            for c in build_cases(task, split):
                assert c.seed not in seeds
                seeds.add(c.seed)
                assert not c.bias and not c.actuator_delay and not c.sensor_delay
                assert (c.noise, c.pulse) == (
                    0.0015 if c.group == "noise" else 0,
                    0.6 if c.group == "disturbance" else 0,
                )


def test_trim_and_slip() -> None:
    """延迟启动保持标称悬停，左轮衰减只在显式选择后出现。"""
    sim = Simulator(Scenario("rotor", 42, variant=2, actuator_delay=1))
    sim.reset()
    step = sim.step((0.0, 0.0))
    assert step.applied == (4.9, 4.9) and step.state[4] == 0
    x = (1.0, 0.0, 0.0, 0.0, 0.0)
    assert Rover(5).advance(x, (5, 5), 0)[4] == 0
    assert Rover(5, slip=True).advance(x, (5, 5), 0)[4] > 0
    assert abs(Rover(1).reference(10)[2]) <= 3.142
    make_controller("motor", "pi", {"ki": 0.0})
    make_controller("cartpole", "lqr", {"q_angle": 0.0})
    with pytest.raises(ValueError):
        make_controller("rover", "pursuit", {"lookahead": 0.0})


def test_applied_input_and_windup() -> None:
    """以延迟一拍的电机验证卡尔曼预测使用实际电压，并检查 LQI 反向恢复。"""
    np = pytest.importorskip("numpy")
    pytest.importorskip("scipy")
    from robot_control_lab.linear import LQI, KalmanFilter, StateSpace

    system = StateSpace(((-0.5, 50), (-5, -50)), ((0.0,), (50.0,))).discrete(0.01)
    unit = np.eye(2)
    kf = KalmanFilter(system, unit, unit * 0, unit, (0, 0), unit * 0)
    sim = Simulator(Scenario("motor", 1, actuator_delay=1), estimator=kf)
    sim.reset()
    for _ in range(30):
        step = sim.step((15.0,))
        assert step.observation == pytest.approx(step.state, abs=0.01)
    lqi = make_controller("motor", "lqi")
    assert isinstance(lqi, LQI)
    for _ in range(100):
        lqi.act((0, 0), (100,))
    assert abs(lqi.integral[0]) < 4
    previous = lqi.integral[0]
    lqi.act((0, 0), (-100,))
    assert lqi.integral[0] > previous
