"""评测完整性、异常路径及所有冻结网络的回归测试。"""

import json
from pathlib import Path

import pytest

from robot_control_lab.cases import TASKS, Scenario
from robot_control_lab.core import Vector
from robot_control_lab.simulation import Simulator
from robot_control_lab.study import WEIGHTS, _load, episode, evaluate, verify


def test_registry() -> None:
    """旧的 4096 步试跑可以推理，但禁止混入修订后的正式评测。"""
    from robot_control_lab.inference import load_policy

    for task in TASKS:
        for method in ("ppo", "sac"):
            for seed in (11, 22, 33):
                item = WEIGHTS / f"{task}-{method}-{seed}.json"
                assert load_policy(item).steps == 4096
                with pytest.raises(ValueError, match="预算"):
                    _load(task, method, seed, WEIGHTS)


def test_repeat(tmp_path: Path) -> None:
    """用临时目录验证读取复算、已有目录保护和缺失数据检测。"""
    out = tmp_path / "trial"
    summary = evaluate(out, ["rover"])
    assert summary == verify(out)
    assert summary["count"] == 48
    with pytest.raises(FileExistsError):
        evaluate(out, ["rover"])
    records = out / "episodes.jsonl"
    row = json.loads(records.read_text(encoding="utf8").splitlines()[0])
    assert len(row["trace"][0]["applied"]) == 2
    records.write_text("", encoding="utf-8")
    with pytest.raises(ValueError, match="摘要"):
        verify(out)


def test_failure() -> None:
    """验证无效控制动作记入分母，真实仿真不会推进。"""

    class Broken:
        """模拟首拍输出非有限值的控制器。"""

        def reset(self) -> None:
            """无需初始化。"""

        def act(self, observation: Vector, target: Vector) -> Vector:
            """给定观测与目标，返回非法的单通道元组。"""
            return (float("nan"),)

    row = episode(Simulator(Scenario("motor", 1)), Broken(), "broken")
    assert row["status"] == "failure" and row["trace"] == []


def test_custom_metric() -> None:
    """检查自定义指标可添加到单回合结果，且不能更改公共评分。"""
    from robot_control_lab.models import make_controller

    sim = Simulator(Scenario("motor", 1))
    policy = make_controller("motor", "pi")
    row = episode(sim, policy, "pi", lambda trace: {"n": len(trace)})
    assert row["metrics"]["n"] == 200
    with pytest.raises(ValueError, match="覆盖"):
        episode(sim, policy, "pi", lambda trace: {"rmse": 0})
