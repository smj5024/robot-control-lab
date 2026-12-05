"""Deterministic integration fixture for the harness. Both policies are test doubles."""

from __future__ import annotations

import random
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

from .runner import Case, StepInput
from .study import Controller, run_study


class _Counter:
    dt = 1.0
    action_limits = (-1.0, 1.0)
    observation_fields = ("value",)

    def reset(self, initial_state: tuple[float, ...]) -> None:
        (self.value,) = initial_state

    def observe(self, noise: tuple[float, ...]) -> dict[str, float]:
        return {"value": self.value + noise[0]}

    def snapshot(self) -> dict[str, float]:
        return {"value": self.value}

    def advance(self, applied_action: float, disturbance: tuple[float, ...]) -> None:
        self.value += applied_action + disturbance[0]

    def outcome(self) -> tuple[Literal["success", "failure"], str] | None:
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
        applied = [row for row in trace if row["state_after"] is not None]
        values = [abs(row["state_after"]["value"]) for row in applied]
        return {
            "tracking_error": sum(values) / len(values) if values else None,
            "control_effort": sum(abs(row["applied_action"]) * self.dt for row in applied),
            "recovery_time": None,  # This fixture defines no recovery event.
        }


@dataclass(frozen=True)
class _TestPolicy:
    gain: float

    def reset(self) -> None:
        pass

    def act(self, observation: Mapping[str, float]) -> float:
        return self.gain * observation["value"]


def demo(output: Path) -> dict[str, Any]:
    """Run two interface doubles on the same three short cases."""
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
                "baseline-double", "traditional", "gain=-2", None, lambda: _TestPolicy(-2)
            ),
            Controller("policy-double", "rl", "gain=0.5", 0, lambda: _TestPolicy(0.5)),
        ),
        cases=cases,
    )
