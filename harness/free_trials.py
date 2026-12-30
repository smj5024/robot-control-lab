"""固定 a12，使用相同初态、采样与执行器比较两种 MPC 改造和三条旧基线。"""

from __future__ import annotations

from dataclasses import asdict, replace

from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from robot_control_lab.free_mpc import LinearConfig, LinearMPC, ReleasedMPC
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Simulator
from robot_control_lab.speed_guard import GuardConfig, SpeedGuard

from .estimation_cases import Sample
from .mpc_trials import baseline
from .stability_trials import OFF, Extended


def run_one(sample: Sample, name: str, cfg: MPCConfig, options: dict) -> dict:
    """按工况 sample、方法名 name、原设置 cfg 和参数 options 返回完整闭环记录。"""
    if sample.trial.case.split != "dev":
        raise ValueError("本轮只运行开发研究")
    policy, a12 = baseline()
    obs = AppliedEstimate(a12)
    controller: MatrixLQR | SpeedGuard | CartMPC | LinearMPC
    if name == "lqr":
        controller = policy
    elif name == "g13":
        controller = SpeedGuard(policy, obs, GuardConfig(**options))
    elif name == "m33":
        controller = CartMPC(policy, obs, cfg)
    elif name == "released":
        controller = ReleasedMPC(policy, obs, cfg)
    else:
        controller = LinearMPC(obs, LinearConfig(**options))
    controller.reset()
    t = sample.trial
    sim = Simulator(t.case, plant=t.plant, estimator=obs)
    x, target = sim.reset()
    trace = []
    while not sim.done:
        state = sim.state
        measurement = sim.measurement
        probability = obs.probability
        previous = obs.previous
        command = controller.act(x, target)
        local = isinstance(controller, CartMPC) and controller.active
        independent = isinstance(controller, LinearMPC)
        limited = controller.limited if isinstance(controller, LinearMPC) else local
        step = sim.step(command)
        force = step.applied[0]
        delta = 0.0 if previous is None else force - previous
        if limited and abs(delta) > cfg.limit + 1e-7:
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
                mpc=local or independent,
                limited=limited,
                p=probability,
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
    """对同一工况 sample 以参数表 params、原规划设置 cfg 运行全部控制器。"""
    return [run_one(sample, k, cfg, v) for k, v in params.items()]
