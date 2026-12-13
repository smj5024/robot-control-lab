"""按同一工况独立重置并运行单输入控制器。"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from math import isfinite
from numbers import Real
from types import MappingProxyType
from typing import Any, Literal, Protocol


def _number(value: object) -> float:
    """检查 value (object) 是否为有限实数并返回 float，拒绝布尔值。"""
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
    """一拍的外部输入。参数与属性 disturbance、noise 是扰动和观测误差的浮点元组。"""

    disturbance: tuple[float, ...] = ()
    noise: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        """复制并检查两组外部输入，拒绝非有限值，返回 None。"""
        object.__setattr__(self, "disturbance", tuple(map(_number, self.disturbance)))
        object.__setattr__(self, "noise", tuple(map(_number, self.noise)))


@dataclass(frozen=True)
class Case:
    """完整工况。参数与属性 scenario (str) 和 seed (int) 标识样本，
    initial_state 是初态元组，inputs 是按时间排序的 StepInput 元组。
    """

    scenario: str
    seed: int
    initial_state: tuple[float, ...]
    inputs: tuple[StepInput, ...]

    def __post_init__(self) -> None:
        """验证工况标识与输入时序，复制初态和逐拍条件，返回 None。"""
        if not isinstance(self.scenario, str) or not self.scenario.strip():
            raise ValueError("scenario must be a non-empty string")
        if type(self.seed) is not int:
            raise ValueError("seed must be an integer")
        object.__setattr__(
            self, "initial_state", tuple(map(_number, self.initial_state))
        )
        steps = tuple(self.inputs)
        if not steps or not all(isinstance(item, StepInput) for item in steps):
            raise ValueError("inputs must contain at least one StepInput")
        object.__setattr__(self, "inputs", steps)


class Policy(Protocol):
    """单输入控制器接口，仅使用本拍可见观测和算法内部记忆。"""

    def reset(self) -> None:
        """清空前一个回合的控制器记忆，返回 None。"""
        ...

    def act(self, observation: Mapping[str, float]) -> float:
        """输入 observation (只读浮点映射)，返回单个请求动作 float。"""
        ...


class Benchmark(Protocol):
    """被控对象及任务判据接口。dt 为周期，action_limits 为限幅范围，
    observation_fields 依次列出控制器可见字段。
    """

    dt: float
    action_limits: tuple[float, float]

    @property
    def observation_fields(self) -> tuple[str, ...]:
        """返回按观测顺序排列的只读字段名元组，长度随模型变化。"""
        ...

    def reset(self, initial_state: tuple[float, ...]) -> None:
        """传入 initial_state (浮点元组)，重置物理和计分状态，返回 None。"""
        ...

    def observe(self, noise: tuple[float, ...]) -> Mapping[str, float]:
        """输入 noise (误差元组)，返回允许传给控制器的观测映射。"""
        ...

    def snapshot(self) -> Mapping[str, float]:
        """返回用于审计和回放的物理状态映射。"""
        ...

    def advance(self, applied_action: float, disturbance: tuple[float, ...]) -> None:
        """按 applied_action (float)、disturbance (元组) 推进，返回 None。"""
        ...

    def outcome(self) -> tuple[Literal["success", "failure"], str] | None:
        """返回终止状态和原因的元组，尚未终止返回 None。"""
        ...

    def score(
        self,
        status: str,
        reason: str,
        initial: Mapping[str, float],
        trace: Sequence[Mapping[str, Any]],
    ) -> Mapping[str, float | None]:
        """输入 status、reason (str)、initial (初态映射)、trace (记录序列)。
        返回各指标到浮点值或 None 的映射。
        """
        ...


def _snapshot(benchmark: Benchmark) -> dict[str, float]:
    """从 benchmark (Benchmark) 读取状态，校验字段名并返回有限真值字典。"""
    state = benchmark.snapshot()
    if any(not isinstance(key, str) for key in state):
        raise ValueError("snapshot keys must be strings")
    return {key: _number(value) for key, value in state.items()}


def _outcome(benchmark: Benchmark) -> tuple[str, str] | None:
    """校验 benchmark (Benchmark) 给出的状态及原因元组并返回，未终止返回 None。"""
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
    """按 case (Case) 执行一次，返回每次尝试动作都留有记录的回合字典。
    benchmark_factory 和 policy_factory 是无参工厂，分别创建物理模型和策略。
    输入耗尽记为超时，策略创建、重置及动作异常记为失败。仿真或计分错误直接抛出。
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
    metrics = {
        key: None if value is None else _number(value) for key, value in scores.items()
    }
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
