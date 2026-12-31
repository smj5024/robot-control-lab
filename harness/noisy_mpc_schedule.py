"""带噪倒立摆局部调权的装配与步进，保持原 75 Hz 观测、执行器和终止判据。"""

from __future__ import annotations

from dataclasses import asdict, replace

import numpy as np

from robot_control_lab.cart_filter import _model
from robot_control_lab.impact_filter import ImpactKalman
from robot_control_lab.mpc import LinearMPC, Tuning
from robot_control_lab.mpc_schedule import WeightSchedule, forecast_map

from .clean_trials import prediction
from .dense_feedback import DenseCase
from .feedback_cases import NoiseCase
from .feedback_study import _metrics, _request
from .noisy_mpc_cases import baselines

LOCAL = Tuning(12, (380, 50, 2000, 0.09), slew_cost=3.05)
# 两个分段方案依次存放平稳段 S、接近容差边界时的 S、风险阈值。
SWITCH = {"guard": (3.2, 0.7, 0.72), "early": (3.6, 1.0, 0.55)}
PROFILES = (*SWITCH, "local")


def make_schedule(case: NoiseCase, name: str) -> WeightSchedule:
    """按工况 case 的公开硬件规格和方案名 name 构造三组同模型的 MPC。"""
    baseline = baselines()["mpc"]
    if not isinstance(baseline, Tuning):
        raise TypeError("缺少原 MPC 权重")
    setup = case.clean()
    hardware = dict(limit=setup.limit, slew=setup.slew, rail=setup.rail)
    original = LinearMPC(prediction(baseline), **hardware)
    forecast = forecast_map(*_model(), original.prediction.free)
    if name == "local":
        calm = urgent = LinearMPC(prediction(LOCAL), **hardware)
        threshold = 0.0
    else:
        low, high, threshold = SWITCH[name]
        calm = LinearMPC(prediction(replace(baseline, slew_cost=low)), **hardware)
        urgent = LinearMPC(prediction(replace(baseline, slew_cost=high)), **hardware)
    return WeightSchedule(original, calm, urgent, threshold, forecast)


def run_schedule(
    case: NoiseCase, profile: WeightSchedule
) -> tuple[dict, list[list[float]]]:
    """以工况 case 和参数方案 profile 仿真，返回原计分字典及 18 列 SI 轨迹。"""
    observer = ImpactKalman(case.scale)
    sim = DenseCase(**asdict(case)).make_sim(observer)
    obs, ref = sim.reset()
    previous = 0.0
    trace = []
    recovery = None
    boosts = 0
    status, error = "timeout", ""
    while not sim.done:
        # 决策只使用估计和上拍力。真值与测量只留作事后计分。
        policy = profile.choose(obs, previous)
        policy.applied(previous)
        before = [*sim.state, *sim.measurement, *obs]
        boosts += int(observer.boost)
        try:
            command = _request(policy, obs, ref)
            step = sim.step(command)
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            status, error = "error", str(exc)
            break
        previous = step.applied[0]
        trace.append([*before, command[0], previous, *step.state])
        obs, ref = step.observation, step.target
        if case.pulse and recovery is None and sim.index >= 42 and sim.dwell >= 8:
            recovery = (sim.index - 34) * sim.plant.dt
        if step.terminated:
            status = "failed"
        elif step.success:
            status = "success"
    row = dict(status=status, error=error, recovery_s=recovery, boosts=boosts)
    if status in ("success", "timeout"):
        row.update(_metrics(trace))
    return row, trace
