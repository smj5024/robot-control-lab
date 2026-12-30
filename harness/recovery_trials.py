"""复用冻结 g13、m33 的控制循环，独立记录恢复阶段和干扰后的实加力。"""

from __future__ import annotations

import json
from itertools import pairwise
from math import sqrt
from statistics import fmean

from robot_control_lab.cart_mpc import AppliedEstimate, MPCConfig
from robot_control_lab.core import Vector
from robot_control_lab.precision_study import _position
from robot_control_lab.recovery_mpc import RecoveryConfig, RecoveryMPC
from robot_control_lab.simulation import Simulator
from robot_control_lab.speed_guard import GuardConfig
from robot_control_lab.study import episode

from . import jitter_study, mpc_cases, mpc_study, mpc_trials
from .estimation_cases import Sample
from .estimation_score import terminal
from .jitter_probe import jitter
from .kalman_study import _digest
from .servo_score import points
from .servo_tune import ROOT

M33 = "b27f4cced06141a0be63afb36887edf8c20b2742e8e599bc31d3bcd6971d2005"


def references() -> tuple[dict[str, str], GuardConfig, dict]:
    """无入参。返回核实过的依赖摘要、g13 与 m33 配置，需完整 Git 历史。"""
    policy, _ = mpc_trials.baseline()
    files, _, _ = jitter_study.inputs(policy)
    _, guard, name = jitter_study.approved(files, jitter_study.settings())
    if name != "g13" or _digest(mpc_study.FREEZE) != M33:
        raise ValueError("历史反馈器或冻结记录已改变")
    params: dict[str, dict] = {"a12": {}, "g13": {}}
    for group in mpc_cases.settings()["rounds"]:
        params.update(group)
    files = mpc_study._sources(files)
    selected, _ = mpc_study.frozen(files, params, False)
    if (
        selected != "m33"
        or json.loads(mpc_study.FREEZE.read_bytes())["selected"] != "m33"
    ):
        raise ValueError("没有匹配到开发冻结的 m33")
    files[mpc_study.FREEZE.relative_to(ROOT).as_posix()] = M33
    return files, guard, params[selected]


class RecordedRecovery(RecoveryMPC):
    """为实验保存逐拍模式与受扰概率，不接收物理真值。"""

    def reset(self) -> None:
        """无入参。重置控制器与阶段标记。"""
        super().reset()
        self.log: list[tuple[str, bool, float]] = []

    def act(self, observation: Vector, target: Vector) -> Vector:
        """由状态估计 observation 与目标 target 计算推力元组（N），附记工作模式。"""
        force = super().act(observation, target)
        self.log.append((self.phase, self.active, self.observer.probability))
        return force


def _candidate(
    sample: Sample, name: str, nominal: MPCConfig, cfg: RecoveryConfig
) -> dict:
    """以 sample 工况、方法名 name、基准 nominal 和恢复配置 cfg 返回单回合记录。"""
    policy, a12 = mpc_trials.baseline()
    obs = AppliedEstimate(a12)
    control = RecordedRecovery(policy, obs, nominal, cfg)
    t = sample.trial
    sim = Simulator(t.case, plant=t.plant, estimator=obs)
    row = episode(sim, control, name, metric=_position)
    trace = row["trace"]
    row["metrics"].pop("inference_us", None)
    for step, (phase, active, p) in zip(trace, control.log, strict=True):
        del step["inference_ns"]
        step.update(phase=phase, mpc=active, shock_probability=p)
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


def _audit(row: dict, limit: float) -> None:
    """在回合 row 完成后从实加力核查局部力差限值 limit（N），记录脉冲后抖动。"""
    trace = row["trace"]
    du = [abs(b["applied"][0] - a["applied"][0]) for a, b in pairwise(trace)]
    active = [d for d, s in zip(du, trace[1:], strict=True) if s["mpc"]]
    if max(active, default=0) > limit + 1e-10:
        raise ValueError("生效拍超过 m33 推力差限制")
    # 从脉冲结束后第一拍与上一拍之差开始，全段计入，未恢复也保留。
    end = max((i + 1 for i, s in enumerate(trace) if s["pulse"]), default=0)
    tail = du[end - 1 :] if end else []
    phases = [s.get("phase") for s in trace]
    row.update(
        steps=len(trace),
        planned=len(active),
        max_du=max(du, default=0.0),
        max_planned=max(active, default=0.0),
        recover_steps=phases.count("recover"),
        post_du=sqrt(fmean(d * d for d in tail)) if tail else None,
        shock_seen=any(s.get("shock_probability", 0) >= 0.5 for s in trace),
    )


def compare(
    sample: Sample, *, params: dict[str, dict], guard: GuardConfig
) -> list[dict]:
    """按同一工况 sample 独立运行 guard、m33 和候选 params，返回闭环记录列表。"""
    refs = {"g13": {}, "m33": params["m33"]}
    rows = mpc_trials.compare(sample, params=refs, guard=guard)
    nominal = MPCConfig(**refs["m33"])
    for name, options in params.items():
        if name not in refs:
            rows.append(_candidate(sample, name, nominal, RecoveryConfig(**options)))
    for row in rows:
        _audit(row, nominal.limit)
    return rows
