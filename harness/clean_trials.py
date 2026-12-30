"""先验等价性校验和无噪声倒立摆闭环。只把本拍观测及硬件规格交给策略。"""

from __future__ import annotations

from functools import lru_cache
from math import degrees, sqrt
from statistics import fmean
from time import perf_counter_ns

import numpy as np

from robot_control_lab.core import Controller
from robot_control_lab.linear import StateSpace
from robot_control_lab.mpc import LinearMPC, Prediction, Tuning
from robot_control_lab.regulators import MatrixLQR

from .benchmarks.cartpole import CONTROL_HZ, linear_model
from .clean_cases import CleanCase
from .servo_tune import build


@lru_cache(maxsize=24)
def prediction(tuning: Tuning) -> Prediction:
    """用权重 tuning 和标称参数返回独立预测器，不读取工况的真实质量与杆长。"""
    a, b = linear_model()
    system = StateSpace(a, tuple((v,) for v in b)).discrete(1 / CONTROL_HZ)
    return Prediction(system, tuning)


def equivalence(lqr: MatrixLQR, horizons: list[int]) -> dict:
    """对离散 lqr 和预测步数列表 horizons 核验无约束首拍增益，返回误差字典。"""
    # 首拍是四维状态的线性函数。四个单位基向量就能确定全部增益。
    if lqr.discretization != "zoh":
        raise ValueError("对照必须使用零阶保持")
    errors = {}
    for n in horizons:
        p = prediction(Tuning(n, lqr.q_diag, lqr.r_force))
        mpc = LinearMPC(p)
        forces = [mpc.solve(tuple(row))[0] for row in np.eye(4)]
        diff = float(np.max(np.abs(forces + np.array(lqr.gain))))
        if not diff <= 1e-8:
            raise ArithmeticError("无约束首拍增益与冻结 LQR 不等价")
        errors[str(n)] = diff
    return errors


def controller(case: CleanCase, spec: Tuning | dict) -> Controller:
    """按 case 的公开硬件限制和 spec 配置，返回全新 PID、LQR 或独立 MPC。"""
    if isinstance(spec, dict):
        return build(spec)
    return LinearMPC(prediction(spec), limit=case.limit, slew=case.slew, rail=case.rail)


def episode(case: CleanCase, spec: Tuning | dict) -> tuple[dict, list, list[int]]:
    """输入配对工况 case 和规格 spec，返回回合指标、逐拍记录和推理耗时（ns）。"""
    sim = case.make_sim()
    policy = controller(case, spec)
    policy.reset()
    obs, ref = sim.reset()
    trace: list = []
    times: list[int] = []
    last_unstable = 0
    recovery = None
    status = "timeout"
    error = ""
    previous = 0.0
    while not sim.done:
        start = perf_counter_ns()
        try:
            command = policy.act(obs, ref)
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            error = str(exc)
            status = "error"
            break
        times.append(perf_counter_ns() - start)
        step = sim.step(command)
        force = step.applied[0]
        if abs(force) > case.limit + 1e-8 or abs(force - previous) > case.slew + 1e-8:
            raise ArithmeticError("公共执行器违规")
        if isinstance(policy, LinearMPC):
            if abs(force - command[0]) > 1e-6:
                raise ArithmeticError("MPC 请求违反硬件限制")
            policy.applied(force)
        previous = force
        trace.append([*step.state, command[0], force, step.disturbance, sim.dwell])
        if not sim.dwell:
            last_unstable = sim.index
        # 外力在第 34 拍结束，必须重新积累 8 个无外力样本。
        if case.group == "pulse" and recovery is None and sim.index >= 42:
            if sim.dwell >= 8:
                recovery = (sim.index - 34) / CONTROL_HZ
        if step.terminated:
            status = "failed"
        elif step.success:
            status = "success"
        obs, ref = step.observation, step.target
    row = dict(
        key=case.key,
        group=case.group,
        block=case.block,
        status=status,
        error=error,
        recovery_s=recovery,
        steps=len(trace),
        constrained=policy.constrained if isinstance(policy, LinearMPC) else 0,
        fallbacks=policy.fallbacks if isinstance(policy, LinearMPC) else 0,
    )
    if status == "success":
        # 误差、能耗和力差用全部 90 拍。相邻差从第二拍起算。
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
