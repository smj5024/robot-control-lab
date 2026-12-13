"""用二维模型和历史回放复核通用时钟及异常边界。"""

import json

import pytest

from replay.loader import pair_episodes, parse_episodes_jsonl, sample_episode_at_time
from robot_control_lab import Channel, Scenario, build_cases
from robot_control_lab.core import Vector
from robot_control_lab.simulation import Actuator, Simulator


class Plane:
    """无外部依赖的平面测试件，周期 0.1 秒，总共 6 拍。"""

    dt = 0.1
    steps = 6
    tolerance = 0.1
    states = (Channel("x", "m", -2, 2), Channel("y", "m", -1, 1))
    actions = (Channel("a", "N", -1, 1), Channel("b", "N", 0, 2))
    initial = (0.0, 0.0)
    targets = states

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """输入平面状态、两轴动作和扰动，返回下一拍位置。"""
        return (state[0] + action[0] + disturbance, state[1] + action[1])

    def reference(self, t: float) -> Vector:
        """输入时刻 t（秒），返回固定原点坐标。"""
        return self.initial

    def stable(self, state: Vector, target: Vector) -> bool:
        """比较两个位置元组，返回是否达到要求。"""
        return self.error(state, target) <= self.tolerance

    def failed(self, state: Vector) -> bool:
        """输入位置元组，判断是否越界。"""
        return abs(state[0]) > 1

    def error(self, state: Vector, target: Vector) -> float:
        """返回状态与目标横坐标的绝对差，单位米。"""
        return abs(state[0] - target[0])


def test_action_limits() -> None:
    """逐轴检查上下限、无效数值、维度和一拍延迟。"""
    a = Actuator(Plane.actions, 1)
    assert a.apply((4.0, -2.0)) == (0, 0)
    assert a.saturated
    assert a.apply((-3.0, 5.0)) == (1, 0)
    with pytest.raises(ValueError):
        a.apply((0.0,))
    with pytest.raises(ValueError):
        a.apply((float("nan"), 0.0))
    assert a.apply((0.0, 0.0)) == (-1, 2)


def test_sensor_and_clock() -> None:
    """复核传感延迟、真值评分与回合边界。"""
    sim = Simulator(Scenario("plane", 1, sensor_delay=1), plant=Plane())
    sim.reset()
    first = sim.step((1.0, 0.0))
    assert first.observation == (0, 0) and first.error == 1
    assert sim.step((1.0, 0.0)).terminated
    with pytest.raises(RuntimeError):
        sim.step((0.0, 0.0))
    sim.reset()
    last = [sim.step((0.0, 0.0)) for _ in range(6)][-1]
    assert last.success and last.truncated and not last.terminated


def test_split() -> None:
    """确认训练、选模和正式评测的种子、条件相互隔离。"""
    cases = [c for part in ("train", "dev", "test") for c in build_cases("motor", part)]
    assert len({c.seed for c in cases}) == 72
    assert len({(c.variant, c.group, c.scale) for c in cases}) == 72


def test_policy_failure_replay() -> None:
    """控制器首拍异常时保留失败原因、零时长与初始姿态。"""
    empty = dict(requested_action=None, applied_action=None, state_after=None)
    episode = dict(
        controller_id="bad",
        scenario="test",
        seed=1,
        status="failure",
        initial_state=dict(x=0, v=0, theta=0, omega=0),
        reason="invalid_policy_action",
        trace=[empty],
    )
    records = parse_episodes_jsonl(json.dumps(episode))
    assert pair_episodes(records)[0]["duration_s"] == 0.0
    assert sample_episode_at_time(records[0], 0.2)["is_initial"]
    episode["trace"] = [empty, empty]
    with pytest.raises(ValueError):
        parse_episodes_jsonl(json.dumps(episode))
