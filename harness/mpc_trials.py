"""以同一冻结反馈器和自适应估计器运行配对闭环，区分规划与直通。"""

from __future__ import annotations

from functools import lru_cache
from itertools import pairwise

from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from robot_control_lab.core import Vector
from robot_control_lab.innovation import InnovationConfig
from robot_control_lab.precision_study import _position
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Simulator
from robot_control_lab.speed_guard import GuardConfig, SpeedGuard
from robot_control_lab.study import episode

from . import jitter_study
from .estimation_cases import Sample, fixed_lqr
from .estimation_score import terminal
from .jitter_probe import jitter
from .servo_score import points


class RecordedMPC(CartMPC):
    """为实验保存 enabled 列表，逐拍标出三拍规划是否生效。"""

    def reset(self) -> None:
        """无入参。清空回合记录并复位控制器。"""
        super().reset()
        self.enabled: list[bool] = []

    def act(self, observation: Vector, target: Vector) -> Vector:
        """给定估计 observation 和目标 target，记录工作模式并返回推力（N）。"""
        force = super().act(observation, target)
        self.enabled.append(self.active)
        return force


@lru_cache(maxsize=1)
def baseline() -> tuple[MatrixLQR, InnovationConfig]:
    """无入参。每个进程只加载一次冻结 LQR 8 和 a12，重置由公共循环负责。"""
    policy = fixed_lqr()
    _, _, a12 = jitter_study.inputs(policy)
    return policy, a12


def compare(
    sample: Sample, *, params: dict[str, dict], guard: GuardConfig
) -> list[dict]:
    """以同工况 sample 运行基准 guard 及候选 params，返回逐拍闭环记录列表。"""
    policy, a12 = baseline()
    rows = []
    for name, options in params.items():
        obs = AppliedEstimate(a12)
        control: MatrixLQR | SpeedGuard | RecordedMPC
        if name == "a12":
            control = policy
        elif name == "g13":
            control = SpeedGuard(policy, obs, guard)
        else:
            control = RecordedMPC(policy, obs, MPCConfig(**options))
        trial = sample.trial
        sim = Simulator(trial.case, plant=trial.plant, estimator=obs)
        row = episode(sim, control, name, metric=_position)
        trace = row["trace"]
        row["metrics"].pop("inference_us", None)
        for step in trace:
            del step["inference_ns"]
        active = [False] * len(trace)
        misses = 0
        if isinstance(control, RecordedMPC):
            active = control.enabled
            misses = control.soft_misses
        for step, flag in zip(trace, active, strict=True):
            step["mpc"] = flag
        # 从电机实际输出独立复核，含从 LQR 进入规划区的那拍。
        du = [abs(b["applied"][0] - a["applied"][0]) for a, b in pairwise(trace)]
        planned = [d for d, flag in zip(du, active[1:], strict=True) if flag]
        if planned and max(planned) > options["limit"] + 1e-10:
            raise ValueError("MPC 生效拍违反推力差硬约束")
        row.update(
            case_id=sample.key,
            block=sample.block,
            group=sample.group,
            points=points(row),
            terminal=terminal(row),
            jitter=jitter(row) if trace else None,
            planned=len(planned),
            steps=len(trace),
            soft_misses=misses,
            max_planned=max(planned, default=0.0),
            max_du=max(du, default=0.0),
        )
        rows.append(row)
    return rows
