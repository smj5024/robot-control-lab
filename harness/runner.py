"""Run one independently reset, scalar-action controller on a shared case."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from math import isfinite
from numbers import Real
from types import MappingProxyType
from typing import Any, Literal, Protocol


def _number(value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError("expected a real number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError("number is outside the finite float range") from exc
    if not isfinite(result):
        raise ValueError("expected a finite number")
    return result


@dataclass(frozen=True)
class StepInput:
    """External inputs applied during one control interval."""

    disturbance: tuple[float, ...] = ()
    noise: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        object.__setattr__(self, "disturbance", tuple(map(_number, self.disturbance)))
        object.__setattr__(self, "noise", tuple(map(_number, self.noise)))


@dataclass(frozen=True)
class Case:
    scenario: str
    seed: int
    initial_state: tuple[float, ...]
    inputs: tuple[StepInput, ...]

    def __post_init__(self) -> None:
        if not isinstance(self.scenario, str) or not self.scenario.strip():
            raise ValueError("scenario must be a non-empty string")
        if type(self.seed) is not int:
            raise ValueError("seed must be an integer")
        object.__setattr__(self, "initial_state", tuple(map(_number, self.initial_state)))
        steps = tuple(self.inputs)
        if not steps or not all(isinstance(item, StepInput) for item in steps):
            raise ValueError("inputs must contain at least one StepInput")
        object.__setattr__(self, "inputs", steps)


class Policy(Protocol):
    def reset(self) -> None: ...

    def act(self, observation: Mapping[str, float]) -> float: ...


class Benchmark(Protocol):
    dt: float
    action_limits: tuple[float, float]
    observation_fields: tuple[str, ...]

    def reset(self, initial_state: tuple[float, ...]) -> None: ...

    def observe(self, noise: tuple[float, ...]) -> Mapping[str, float]: ...

    def snapshot(self) -> Mapping[str, float]: ...

    def advance(self, applied_action: float, disturbance: tuple[float, ...]) -> None: ...

    def outcome(self) -> tuple[Literal["success", "failure"], str] | None: ...

    def score(
        self,
        status: str,
        reason: str,
        initial: Mapping[str, float],
        trace: Sequence[Mapping[str, Any]],
    ) -> Mapping[str, float | None]: ...


def _snapshot(benchmark: Benchmark) -> dict[str, float]:
    state = benchmark.snapshot()
    if any(not isinstance(key, str) for key in state):
        raise ValueError("snapshot keys must be strings")
    return {key: _number(value) for key, value in state.items()}


def _outcome(benchmark: Benchmark) -> tuple[str, str] | None:
    outcome = benchmark.outcome()
    if outcome is None:
        return None
    status, reason = outcome
    if (
        status not in ("success", "failure")
        or not isinstance(reason, str)
        or not reason.strip()
    ):
        raise ValueError("outcome must have a terminal status and a non-empty reason")
    return status, reason


def run_episode(
    benchmark_factory: Callable[[], Benchmark],
    policy_factory: Callable[[], Policy],
    case: Case,
) -> dict[str, Any]:
    """Replay a case and return a JSON-ready episode with one row per attempted step.

    The benchmark supplies terminal and scoring rules. Exhausting the schedule
    without a terminal outcome is a timeout. Factory/reset/action errors in the
    policy produce failed episodes. Benchmark and scoring errors propagate.
    """
    benchmark = benchmark_factory()
    dt = _number(benchmark.dt)
    lower, upper = map(_number, benchmark.action_limits)
    if dt <= 0 or lower >= upper:
        raise ValueError("invalid sampling interval or action limits")
    fields = tuple(benchmark.observation_fields)
    if (
        not fields
        or not all(isinstance(key, str) and key for key in fields)
        or len(set(fields)) != len(fields)
    ):
        raise ValueError("observation_fields must contain distinct non-empty names")

    benchmark.reset(case.initial_state)
    initial = _snapshot(benchmark)
    end = _outcome(benchmark)
    trace: list[dict[str, Any]] = []
    try:
        policy = policy_factory()
        policy.reset()
    except Exception as exc:
        end = ("failure", f"policy_reset_error: {type(exc).__name__}")

    for index, external in enumerate(case.inputs):
        if end is not None:
            break
        observed = benchmark.observe(external.noise)
        observation = {key: _number(observed[key]) for key in fields}
        row = {
            "step": index,
            "observation": observation,
            "noise": list(external.noise),
            "disturbance": list(external.disturbance),
            "requested_action": None,
            "applied_action": None,
            "state_after": None,
        }
        trace.append(row)
        try:
            request = policy.act(MappingProxyType(observation))
        except Exception as exc:
            end = ("failure", f"policy_action_error: {type(exc).__name__}")
            break
        try:
            requested = _number(request)
        except ValueError:
            end = ("failure", "invalid_policy_action")
            break
        applied = min(upper, max(lower, requested))
        row.update(requested_action=requested, applied_action=applied)
        benchmark.advance(applied, external.disturbance)
        row["state_after"] = _snapshot(benchmark)
        end = _outcome(benchmark)

    status, reason = end if end is not None else ("timeout", "step_limit")
    scores = benchmark.score(status, reason, initial, trace)
    required = {"tracking_error", "control_effort", "recovery_time"}
    if not required.issubset(scores) or any(not isinstance(key, str) for key in scores):
        raise ValueError(
            "score must return named metrics including " + ", ".join(sorted(required))
        )
    metrics = {key: None if value is None else _number(value) for key, value in scores.items()}
    return {
        "scenario": case.scenario,
        "seed": case.seed,
        "initial_state": initial,
        "dt": dt,
        "observation_fields": list(fields),
        "action_limits": [lower, upper],
        "status": status,
        "reason": reason,
        "metrics": metrics,
        "trace": trace,
    }
