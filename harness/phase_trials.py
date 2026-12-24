"""冻结 LQR 8 与 m33，单独替换估计器，记录原时长与恢复后固定窗口。"""

from __future__ import annotations

from dataclasses import asdict, replace
from math import sqrt
from statistics import fmean

from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from robot_control_lab.phase_kalman import PhaseConfig, PhaseEstimate
from robot_control_lab.simulation import Simulator

from .benchmarks.cartpole import STABLE_LIMITS
from .estimation_cases import Sample
from .estimation_score import HOLD
from .mpc_trials import baseline
from .stability_trials import END, OFF, WINDOW, Extended, starts


def run_one(sample: Sample, name: str, cfg: MPCConfig, options: dict) -> dict:
    """按工况 sample、方法名 name、固定规划 cfg 与滤波设置 options 返回一条闭环记录。"""
    policy, a12 = baseline()
    obs = (
        AppliedEstimate(a12)
        if name == "a12"
        else PhaseEstimate(a12, PhaseConfig(**options))
    )
    controller = CartMPC(policy, obs, cfg)
    t = sample.trial
    sim = Simulator(t.case, plant=t.plant, estimator=obs)
    x, target = sim.reset()
    trace = []
    while not sim.done:
        state = sim.state
        measurement = sim.measurement
        probability = obs.probability
        previous = obs.previous
        mode = isinstance(obs, PhaseEstimate) and obs.calm >= obs.options.dwell
        command = controller.act(x, target)
        step = sim.step(command)
        force = step.applied[0]
        delta = 0.0 if previous is None else force - previous
        if controller.active and abs(delta) > cfg.limit + 1e-10:
            raise ValueError("局部 MPC 推力差越界")
        trace.append(
            dict(
                x=x,
                truth=state,
                y=measurement,
                after=step.state,
                stable=sim.dwell > 0,
                force=force,
                delta=delta,
                mpc=controller.active,
                p=probability,
                quiet=mode,
                failed=step.terminated,
            )
        )
        x, target = step.observation, step.target
        if sim.index == OFF and sample.group == "pulse":
            # 外力窗口按原 90 拍计算，撤力后才延长观察，补时不再施加外力。
            plant = Extended(**asdict(t.plant))
            sim.plant = sim.task = plant
            sim.reference = plant.reference
            sim.case = replace(sim.case, pulse=0.0)
    return dict(
        case_id=sample.key,
        controller_id=name,
        block=sample.block,
        group=sample.group,
        trace=trace,
    )


def metrics(row: dict) -> dict:
    """从原始闭环记录 row 计算原 90 拍指标和外力恢复后的连续稳定拍数。"""
    t = row["trace"][:END]
    failed = len(t) < END or t[-1]["failed"]
    tail = t[-HOLD:]
    peak = [max(abs(s["after"][j]) for s in tail) for j in range(4)]
    flags = [v > limit for v, limit in zip(peak, STABLE_LIMITS, strict=True)]
    data: dict = dict(
        success=int(not failed and not any(flags)),
        failure=int(failed),
        last45=int(not failed and all(s["stable"] for s in t[-WINDOW:])),
        last15=int(not failed and all(s["stable"] for s in t[-15:])),
        extra_failure=int(any(s["failed"] for s in row["trace"][END:])),
        position=int(flags[0]),
        speed=int(flags[1]),
        angle=int(flags[2]),
        rate=int(flags[3]),
        peak=peak[1],
        jitter=sqrt(fmean(s["delta"] ** 2 for s in t[-30:])),
        force=sqrt(fmean(s["force"] ** 2 for s in t[-30:])),
        active=sum(s["mpc"] for s in t),
    )
    for j, k in ((2, "theta_rmse"), (3, "omega_rmse")):
        # 施力前的估计只与该拍施力前的状态比较，不能错开一拍。
        data[k] = sqrt(fmean((s["x"][j] - s["truth"][j]) ** 2 for s in t))
    if row["group"] == "pulse":
        first = next(iter(starts(t)), None)
        extra = row["trace"][first : first + WINDOW] if first else []
        ticks = next((i for i, s in enumerate(extra) if not s["stable"]), len(extra))
        data.update(
            recovered=int(first is not None),
            sustained=int(
                first is not None and not failed and all(s["stable"] for s in t[first:])
            ),
            ticks=ticks,
            hold8=int(ticks >= 8),
            hold15=int(ticks >= 15),
            hold45=int(ticks >= WINDOW),
            post=sqrt(fmean(s["delta"] ** 2 for s in t[OFF:]))
            if len(t) > OFF
            else None,
        )
    return data


def compare(sample: Sample, *, params: dict, cfg: MPCConfig) -> list[dict]:
    """对同一工况 sample 按参数表 params 和原规划设置 cfg 跑各估计器。"""
    return [run_one(sample, k, cfg, v) for k, v in params.items()]
