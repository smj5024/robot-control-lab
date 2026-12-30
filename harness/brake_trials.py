"""对齐 g13、m33、r22 与回中制动试验，逐拍核对未切换的控制时段。"""

from __future__ import annotations

from robot_control_lab.brake_mpc import BrakeConfig, BrakeMPC
from robot_control_lab.cart_mpc import AppliedEstimate, MPCConfig
from robot_control_lab.core import Vector
from robot_control_lab.precision_study import _position
from robot_control_lab.simulation import Simulator
from robot_control_lab.speed_guard import GuardConfig
from robot_control_lab.study import episode

from . import mpc_trials, recovery_cases, recovery_study, recovery_trials
from .benchmarks.cartpole import CONTROL_HZ, DURATION_S
from .estimation_cases import Sample
from .estimation_score import HOLD, terminal
from .jitter_probe import jitter
from .kalman_study import _digest
from .servo_score import points
from .servo_tune import ROOT

BASES = ("g13", "m33", "r22")


def references() -> tuple[dict[str, str], GuardConfig, dict]:
    """无入参。返回经原预审提交校验的文件摘要、g13 防护参数和三种对照配置。"""
    files, guard, m33 = recovery_trials.references()
    files = recovery_study._sources(files)
    params: dict[str, dict] = {"g13": {}, "m33": m33}
    for batch in recovery_cases.settings()["rounds"]:
        params.update(batch)
    name, proof = recovery_study.frozen(files, params, True)
    if name != "r22" or proof != "1b49a7bf573bdfe337199f5ad9dfbc6ae251e545":
        raise ValueError("未找到上一轮经预审的 r22")
    for path in (recovery_study.FREEZE, recovery_study.APPROVAL):
        files[path.relative_to(ROOT).as_posix()] = _digest(path)
    return files, guard, {k: params[k] for k in BASES}


class RecordedBrake(BrakeMPC):
    """为实验保存逐拍模式与受扰概率，不接收物理真值。"""

    def reset(self) -> None:
        """无入参。重置控制器与阶段标记。"""
        super().reset()
        self.log: list[tuple[str, bool, int, float]] = []

    def act(self, observation: Vector, target: Vector) -> Vector:
        """由状态估计 observation 与目标 target 计算推力元组（N），附记工作模式。"""
        force = super().act(observation, target)
        self.log.append(
            (self.phase, self.active, self.level, self.observer.probability)
        )
        return force


def _candidate(sample: Sample, name: str, nominal: MPCConfig, cfg: BrakeConfig) -> dict:
    """以 sample 工况、方法名 name、基准 nominal 和恢复配置 cfg 返回单回合记录。"""
    policy, a12 = mpc_trials.baseline()
    obs = AppliedEstimate(a12)
    control = RecordedBrake(policy, obs, nominal, cfg)
    t = sample.trial
    sim = Simulator(t.case, plant=t.plant, estimator=obs)
    row = episode(sim, control, name, metric=_position)
    trace = row["trace"]
    row["metrics"].pop("inference_us", None)
    for step, (phase, active, level, p) in zip(trace, control.log, strict=True):
        del step["inference_ns"]
        step.update(
            phase=phase,
            mpc=active,
            shock_probability=p,
            brake_level=level if phase == "recover" else None,
        )
    row.update(
        case_id=sample.key,
        block=sample.block,
        group=sample.group,
        jitter=jitter(row) if trace else None,
        points=points(row),
        terminal=terminal(row),
        soft_misses=control.soft_misses,
    )
    return row


def _diagnose(row: dict, steps: int) -> None:
    """对回合 row 和应有长度 steps（拍）统计首次恢复后是否持续稳定及回中时机。"""
    trace = row["trace"]
    end = max((i + 1 for i, s in enumerate(trace) if s["pulse"]), default=0)
    first = None
    streak = 0
    # 只在仿真结束后读取真实稳定标志。首次合格之后再跌出，重新达标也不补记。
    if end:
        for i in range(end, len(trace)):
            streak = streak + 1 if trace[i]["stable"] else 0
            if streak == HOLD:
                first = i + 1
                break
    if (first is None) != (row["metrics"]["recovery_s"] is None):
        raise ValueError("首次恢复与原判据不一致")
    start = next((i for i, s in enumerate(trace) if s.get("phase") == "recover"), None)
    row.update(
        first_hold=first,
        sustained=first is not None
        and len(trace) == steps
        and row["status"] == "success"
        and all(s["stable"] for s in trace[first:]),
        last_only=first == steps,
        entered=start,
        premature=start is not None and (not end or start < end),
        missed=bool(end and not any(s.get("phase") == "recover" for s in trace[end:])),
    )


def _prefix(row: dict, reference: dict) -> None:
    """核对候选 row 和 m33 记录 reference，第一次回中生效前的状态与力应完全相同。"""
    n = row["entered"]
    left, right = row["trace"][:n], reference["trace"][:n]
    fields = ("observation", "requested", "applied", "state_after", "mpc")
    if len(left) != len(right) or any(
        a[k] != b[k] for a, b in zip(left, right, strict=True) for k in fields
    ):
        raise ValueError("回中前的轨迹偏离 m33")


def compare(
    sample: Sample, *, params: dict[str, dict], guard: GuardConfig
) -> list[dict]:
    """用 sample 工况、各方法配置 params 与 g13 设置 guard 返回配对回合列表。"""
    refs = {k: params[k] for k in BASES}
    rows = recovery_trials.compare(sample, params=refs, guard=guard)
    nominal = MPCConfig(**params["m33"])
    for name, cfg in params.items():
        if name not in refs:
            row = _candidate(sample, name, nominal, BrakeConfig(**cfg))
            recovery_trials._audit(row, nominal.limit)
            rows.append(row)
    for row in rows:
        _diagnose(row, CONTROL_HZ * DURATION_S)
        if row["controller_id"] not in BASES:
            _prefix(row, rows[1])
    return rows
