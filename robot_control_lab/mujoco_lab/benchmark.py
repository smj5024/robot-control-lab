"""使用固定工况比较轮式迁移、飞行跟踪和足式姿态控制。"""

from __future__ import annotations

import json
from dataclasses import dataclass
from math import dist, hypot, sqrt
from pathlib import Path
from typing import Any

import mujoco as mj

from ..core import Controller
from ..inference import load_policy
from ..models import make_controller, make_plant
from ..simulation import vector
from . import RoverSim
from ._assets import REVISION
from .assets import SOURCES, load_model
from .robots import FlightPD, Gait, RobotSim, flight_target


@dataclass(frozen=True)
class Trial:
    """四秒试验。name 为机型，moving 决定是否移动，gain 为增益比例。

    参数与属性 split、method 是分组和方法字符串，pulse 是带符号外力比例。
    """

    name: str
    moving: bool
    gain: float
    split: str
    method: str
    pulse: float


def _contacts(model: mj.MjModel, data: mj.MjData) -> tuple[str, ...]:
    """按 model 的几何表读取 data 的接触对，返回本拍着地部位名称元组。"""
    feet = set()
    floor = model.geom("floor").id
    for pair in data.contact:
        if pair.geom1 == floor:
            foot = pair.geom2
        elif pair.geom2 == floor:
            foot = pair.geom1
        else:
            continue
        feet.add(model.geom(foot).name or model.body(model.geom_bodyid[foot]).name)
    return tuple(sorted(feet))


def robot_episode(
    model: mj.MjModel, trial: Trial, policy: Controller | None = None
) -> dict[str, Any]:
    """在 model 中执行 trial 飞行或步态实验，可传入控制器 policy，返回记录字典。"""
    sim = RobotSim(model)
    flyer = trial.name == "cf2"
    if policy is None:
        policy = (
            FlightPD(model, trial.gain)
            if flyer
            else Gait(trial.name, model, trial.gain)
        )
    speed = 0.19 if trial.name == "go1" else 0.08
    minimum_z = {"go1": 0.16, "g1": 0.60, "cf2": 0.05}[trial.name]
    start, duration = {
        "train": (80, 10),
        "dev": (120, 15),
        "test": (230, 15),
        "holdout": (175, 20),
    }[trial.split]
    amplitude = trial.pulse * (0.007 if flyer else 2.0)
    trace = []
    obs = initial = sim.reset()
    policy.reset()
    fell = False
    for index in range(400):
        t = sim.data.time
        force = amplitude if start <= index < start + duration else 0.0
        target = (
            flight_target(t, trial.moving) if flyer else (t if trial.moving else 0.0,)
        )
        cmd = policy.act(obs, target)
        obs = sim.step(cmd, (force, 0.0, 0.0))
        if flyer:
            goal = flight_target(sim.data.time, trial.moving)
        else:
            expected = speed * sim.data.time if trial.moving else 0.0
            goal = (expected, 0.0, initial[2])
        error = dist(obs[:3], goal) if flyer else dist(obs[:2], goal[:2])
        trace.append(
            {
                "time_s": sim.data.time,
                "goal_m": goal,
                "force_x_n": force,
                "request": cmd,
                "applied": sim.data.ctrl.tolist(),
                "state_after": obs,
                "contacts": _contacts(model, sim.data),
                "error_m": error,
            }
        )
        # 机体高度或基座竖直方向的投影过小，判为坠落或跌倒。
        if obs[2] < minimum_z or 1 - 2 * (obs[4] ** 2 + obs[5] ** 2) < 0.75:
            fell = True
            break

    rmse = sqrt(sum(r["error_m"] ** 2 for r in trace) / len(trace))
    if flyer:
        limit = 0.12 if trial.moving else 0.02
        reached = max(r["error_m"] for r in trace[-50:]) <= limit
    elif trial.moving:
        reached = abs(obs[0] / 4 - speed) <= speed * 0.3 and abs(obs[1]) <= 0.15
    else:
        reached = hypot(obs[0], obs[1]) <= 0.05
    return {
        "task": trial.name,
        "split": trial.split,
        "mode": "moving" if trial.moving else "hold",
        "method": trial.method,
        "gain": trial.gain,
        "pulse_n": amplitude,
        "initial": initial,
        "actions": sim.names,
        "goal_speed_m_s": speed if trial.moving and not flyer else None,
        "success": not fell and reached,
        "fell": fell,
        "position_rmse_m": rmse,
        "final_error_m": trace[-1]["error_m"],
        "final_position_m": obs[:3],
        "min_height_m": min(r["state_after"][2] for r in trace),
        "elapsed_s": float(sim.data.time),
        "trace": trace,
    }


def rover_episode(policy: Controller, label: str, variant: int) -> dict[str, Any]:
    """将 policy (控制器)、label (标识) 和 variant (轨迹编号) 组成轮式实验。

    返回记录目标、轮速、位姿、误差与最后半秒稳定情况的字典。
    """
    task = make_plant("rover", variant)
    sim = RoverSim()
    obs = initial = sim.reset()
    policy.reset()
    trace = []
    dwell = 0
    for index in range(task.steps):
        request = policy.act(obs, task.reference(index * sim.dt))
        # 在同一段物理路面模拟左轮传动衰减，所有方法使用相同位置范围。
        factor = 0.55 if variant == 5 and 0.8 <= obs[0] < 1.4 else 1.0
        left, right = vector(request, 2)
        obs = sim.step((min(18.0, max(-18.0, left)) * factor, right))
        goal = task.reference((index + 1) * sim.dt)
        dwell = dwell + 1 if task.stable(obs, goal) else 0
        trace.append(
            {
                "time_s": sim.data.time,
                "goal": goal,
                "request": request,
                "applied": sim.data.ctrl.tolist(),
                "state_after": obs,
                "error_m": task.error(obs, goal),
            }
        )
        if task.failed(obs):
            break
    return {
        "task": "rover",
        "split": "transfer",
        "variant": variant,
        "method": label,
        "initial": initial,
        "success": len(trace) == task.steps and not task.failed(obs) and dwell >= 10,
        "position_rmse_m": sqrt(sum(r["error_m"] ** 2 for r in trace) / len(trace)),
        "trace": trace,
    }


def _rover_policies(weights: Path | None) -> dict[str, Controller]:
    """从 weights (可选目录路径) 验证冻结模型，返回标识到控制器的字典。"""
    policies = {name: make_controller("rover", name) for name in ("pose", "pursuit")}
    if weights is not None:
        for method in ("ppo", "sac"):
            for seed in (11, 22, 33):
                label = f"rover-{method}-{seed}"
                policy = load_policy(weights / f"{label}.json")
                if (policy.task, policy.method, policy.seed) != ("rover", method, seed):
                    raise ValueError(f"冻结策略与文件名不符：{label}")
                policies[label] = policy
    return policies


def run(directory: Path, out: Path, weights: Path | None = None) -> dict[str, Any]:
    """执行固定试验并返回汇总字典。

    directory 是上游模型目录，out 为新建的输出目录，weights 为可选的轮式策略目录。
    三者均取 Path，原有输出目录会被拒绝。
    """
    policies = _rover_policies(weights)
    models = {name: load_model(name, directory) for name in SOURCES}
    out.mkdir(parents=True, exist_ok=False)
    results = []
    with (out / "episodes.jsonl").open("x", encoding="utf-8") as log:

        def record(row: dict[str, Any]) -> None:
            """将回合 row (字典) 写入独立轨迹文件，保留摘要，无返回值。"""
            log.write(json.dumps(row, allow_nan=False) + "\n")
            log.flush()
            results.append(
                {k: v for k, v in row.items() if k not in ("trace", "initial")}
            )

        for label, policy in policies.items():
            for variant in range(6):
                record(rover_episode(policy, label, variant))

        for name, model in models.items():
            candidates = []
            for gain in (1.0, 0.96, 1.04):
                spec = Trial(name, True, gain, "dev", "candidate", 0.5)
                row = robot_episode(model, spec)
                record(row)
                # 先保证完成，再比较与参考路径的均方根距离。
                candidates.append((not row["success"], row["position_rmse_m"], gain))
            selected = min(candidates)[2]
            record(robot_episode(model, Trial(name, False, 1.0, "test", "hold", 0)))
            for label, gain in (("baseline", 1.0), ("selected", selected)):
                for pulse in (0, 1, -1):
                    spec = Trial(name, True, gain, "test", label, pulse)
                    record(robot_episode(model, spec))

    summary = {
        "mujoco": mj.__version__,
        "menagerie": REVISION,
        "rover_policies": {
            label: getattr(policy, "sha256", None) for label, policy in policies.items()
        },
        "results": results,
    }
    (out / "summary.json").write_text(
        json.dumps(summary, allow_nan=False, indent=2) + "\n", encoding="utf-8"
    )
    return summary
