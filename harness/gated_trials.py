"""冻结 LQR 8 与 m33，单独替换估计器，记录原时长与恢复后固定窗口。"""

from __future__ import annotations

from dataclasses import asdict, replace

from robot_control_lab.cart_mpc import CartMPC, MPCConfig
from robot_control_lab.gated_kalman import GateConfig, GatedEstimate
from robot_control_lab.simulation import Simulator

from .estimation_cases import Sample
from .mpc_trials import baseline
from .phase_trials import run_one as control
from .stability_trials import OFF, Extended


def run_one(sample: Sample, name: str, cfg: MPCConfig, options: dict) -> dict:
    """按工况 sample、方法名 name、固定规划 cfg 与滤波设置 options 返回一条闭环记录。"""
    if "cap" not in options:
        return control(sample, name, cfg, options)
    policy, a12 = baseline()
    obs = GatedEstimate(a12, GateConfig(**options))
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
        # step 会立刻估计下一拍。先保存产生本拍观测的实际预测设置。
        extra, confirmed, scale = obs.extra, obs.confirmed, obs.scale
        z = obs.z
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
                confirmed=confirmed,
                extra=extra,
                scale=scale,
                z=z,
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


def compare(sample: Sample, *, params: dict, cfg: MPCConfig) -> list[dict]:
    """对同一工况 sample 按参数表 params 和原规划设置 cfg 跑各估计器。"""
    return [run_one(sample, k, cfg, v) for k, v in params.items()]
