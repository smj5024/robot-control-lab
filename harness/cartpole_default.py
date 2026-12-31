"""当前倒立摆演示与在用控制器入口。旧实验仍从原来的冻结入口独立复算。"""

from __future__ import annotations

from dataclasses import asdict
from math import degrees, sqrt
from statistics import fmean
from time import perf_counter_ns

import numpy as np

from robot_control_lab.cart_filter import CartKalman
from robot_control_lab.cartpole_mpc import CartpoleMPC
from robot_control_lab.core import Controller
from robot_control_lab.dense_filter import DenseKalman
from robot_control_lab.mpc import Tuning
from robot_control_lab.simulation import Simulator

from . import clean_trials, feedback_study
from .benchmarks.cartpole import CONTROL_HZ
from .clean_cases import CleanCase
from .dense_feedback import DenseCase
from .feedback_cases import NoiseCase
from .noisy_mpc_schedule import LOCAL
from .servo_tune import load


def policies() -> dict[str, dict | Tuning]:
    """无入参。返回 PID、LQR 和唯一在用的分段调权 MPC 配置字典。"""
    selected = load()["selected"]
    return {"pid": selected["pid"], "lqr": selected["lqr"], "mpc": LOCAL}


def controller(case: CleanCase, spec: Tuning | dict = LOCAL) -> Controller:
    """按工况 case 的硬件量程、近直立权重或经典控制器字典 spec 返回控制器。"""
    if isinstance(spec, dict):
        return clean_trials.controller(case, spec)
    return CartpoleMPC(spec, limit=case.limit, slew=case.slew, rail=case.rail)


def _run(
    sim: Simulator,
    policy: CartpoleMPC,
    pulse: bool,
    *,
    clean: CleanCase | None = None,
    estimator: CartKalman | None = None,
) -> tuple[dict, list[list[float]], list[int]]:
    """以 sim、调权控制器 policy 和外力标志 pulse 执行回合。

    clean 为无噪声工况或空，estimator 为可选的滤波器。返回计分字典、
    无噪声 8 列或带噪声 18 列轨迹（国际单位）和无噪声各拍耗时（ns）。
    """
    obs, target = sim.reset()
    trace: list[list[float]] = []
    times: list[int] = []
    status, error = "timeout", ""
    recovery = None
    boosts = last_unstable = 0
    while not sim.done:
        # 真值仅供事后计分。控制器只接收当拍可用的估计、目标、上拍实际力。
        previous = policy.previous
        before = [*sim.state, *sim.measurement, *obs]
        boosts += int(estimator is not None and estimator.boost)
        try:
            start = perf_counter_ns()
            command = policy.act(obs, target)
            elapsed = perf_counter_ns() - start
            step = sim.step(command)
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            status, error = "error", str(exc)
            break
        force = step.applied[0]
        policy.applied(force)
        obs, target = step.observation, step.target
        if clean is None:
            trace.append([*before, command[0], force, *step.state])
        else:
            if (
                abs(force) > clean.limit + 1e-8
                or abs(force - previous) > clean.slew + 1e-8
                or abs(force - command[0]) > 1e-6
            ):
                raise ArithmeticError("无噪声 MPC 或执行器违反硬件限制")
            times.append(elapsed)
            trace.append([*step.state, command[0], force, step.disturbance, sim.dwell])
        if not sim.dwell:
            last_unstable = sim.index
        # 第 34 拍结束时撤力，之后须连续 8 拍满足阈值。
        if pulse and recovery is None and sim.index >= 42 and sim.dwell >= 8:
            recovery = (sim.index - 34) * sim.plant.dt
        if step.terminated:
            status = "failed"
        elif step.success:
            status = "success"

    row: dict = dict(status=status, error=error, recovery_s=recovery)
    if clean is None:
        row["boosts"] = boosts
        if status in ("success", "timeout"):
            row.update(feedback_study._metrics(trace))
    else:
        solvers = (policy.schedule.nominal, policy.schedule.calm)
        row.update(
            key=clean.key,
            group=clean.group,
            block=clean.block,
            steps=len(trace),
            constrained=sum(s.constrained for s in solvers),
            fallbacks=sum(s.fallbacks for s in solvers),
        )
        if status == "success":
            # 无噪声教学页沿用全程力差，首拍与零之间的差不计入。
            u = [r[5] for r in trace]
            row.update(
                position_cm=100 * sqrt(fmean(r[0] ** 2 for r in trace)),
                angle_deg=degrees(sqrt(fmean(r[2] ** 2 for r in trace))),
                settle_s=(last_unstable + 1) / CONTROL_HZ,
                delta_n=sqrt(
                    fmean((b - a) ** 2 for a, b in zip(u[:-1], u[1:], strict=True))
                ),
                energy=sum(v * v for v in u) / CONTROL_HZ,
                peak_n=max(map(abs, u)),
            )
    return row, trace, times


def episode(
    case: CleanCase, spec: Tuning | dict = LOCAL
) -> tuple[dict, list, list[int]]:
    """输入无噪声 case、权重或经典控制器配置 spec，返回指标、轨迹和耗时（ns）。"""
    if isinstance(spec, dict):
        return clean_trials.episode(case, spec)
    policy = controller(case, spec)
    assert isinstance(policy, CartpoleMPC)
    return _run(case.make_sim(), policy, case.group == "pulse", clean=case)


def simulate(
    case: NoiseCase, spec: Tuning | dict = LOCAL, estimator: CartKalman | None = None
) -> tuple[dict, list[list[float]]]:
    """输入带噪工况 case、权重或经典控制器配置 spec、可选估计器 estimator。

    返回计分字典和 18 列轨迹（国际单位），不传估计器时直接反馈测量值。
    """
    if isinstance(spec, dict):
        return feedback_study.simulate(case, spec, estimator)
    if isinstance(estimator, DenseKalman) and case.scale:
        case = DenseCase(**asdict(case))
    policy = controller(case.clean(), spec)
    assert isinstance(policy, CartpoleMPC)
    row, trace, _ = _run(
        case.make_sim(estimator), policy, bool(case.pulse), estimator=estimator
    )
    return row, trace
