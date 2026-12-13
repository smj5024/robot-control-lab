"""确定性评测示例，用两个简化策略检查完整流程。"""

from __future__ import annotations

import random
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

from .runner import Case, StepInput
from .study import Controller, run_study


class _Counter:
    """单变量计数模型。属性 value 为当前值，dt 为一步时长，动作限制在 ±1。"""

    dt = 1.0
    action_limits = (-1.0, 1.0)
    observation_fields = ("value",)

    def reset(self, initial_state: tuple[float, ...]) -> None:
        """从 initial_state (单元素元组) 恢复计数值，返回 None。"""
        (self.value,) = initial_state

    def observe(self, noise: tuple[float, ...]) -> dict[str, float]:
        """叠加 noise (单元素误差元组)，返回包含 value 的观测字典。"""
        return {"value": self.value + noise[0]}

    def snapshot(self) -> dict[str, float]:
        """返回含计数真值的字典。"""
        return {"value": self.value}

    def advance(self, applied_action: float, disturbance: tuple[float, ...]) -> None:
        """加上 applied_action (float) 和 disturbance (单元素扰动元组)，返回 None。"""
        self.value += applied_action + disturbance[0]

    def outcome(self) -> tuple[Literal["success", "failure"], str] | None:
        """返回状态与原因的元组，尚未达到目标或边界时返回 None。"""
        if abs(self.value) <= 0.25:
            return "success", "fixture_target"
        if abs(self.value) >= 3.0:
            return "failure", "fixture_boundary"
        return None

    def score(
        self,
        status: str,
        reason: str,
        initial: Mapping[str, float],
        trace: Sequence[Mapping[str, Any]],
    ) -> dict[str, float | None]:
        """接收 status、reason (str)、initial (映射) 及 trace (记录序列)。
        返回已执行步骤的平均误差、动作开销及空恢复时间组成的字典。
        """
        applied = [row for row in trace if row["state_after"] is not None]
        values = [abs(row["state_after"]["value"]) for row in applied]
        return {
            "tracking_error": sum(values) / len(values) if values else None,
            "control_effort": sum(
                abs(row["applied_action"]) * self.dt for row in applied
            ),
            "recovery_time": None,  # 此示例未设置恢复事件。
        }


@dataclass(frozen=True)
class _TestPolicy:
    """固定比例的示例策略，参数与属性 gain (float) 表示增益。"""

    gain: float

    def reset(self) -> None:
        """示例策略无记忆，重置时返回 None。"""
        pass

    def act(self, observation: Mapping[str, float]) -> float:
        """取 observation (观测映射) 的 value 乘以增益，返回动作 float。"""
        return self.gain * observation["value"]


def demo(output: Path) -> dict[str, Any]:
    """用两种示例策略跑三个短回合，写入 output (Path)，返回汇总字典。"""
    cases = []
    for seed, start in enumerate((1.0, 2.0, 0.5)):
        rng = random.Random(seed)
        inputs = tuple(
            StepInput((rng.uniform(-0.02, 0.02),), (rng.uniform(-0.01, 0.01),))
            for _ in range(2)
        )
        cases.append(Case("counter-fixture", seed, (start,), inputs))
    return run_study(
        output,
        purpose="smoke",
        protocol={
            "id": "counter-fixture",
            "revision": "1",
            "description": "integration fixture",
        },
        benchmark_factory=_Counter,
        controllers=(
            Controller(
                "baseline-double",
                "traditional",
                "gain=-2",
                None,
                lambda: _TestPolicy(-2),
            ),
            Controller("policy-double", "rl", "gain=0.5", 0, lambda: _TestPolicy(0.5)),
        ),
        cases=cases,
    )
