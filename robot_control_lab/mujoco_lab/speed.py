"""Go1 平地变速开发实验。相同摆幅前馈下比较有无速度反馈。"""

from __future__ import annotations

import argparse
import json
from math import isfinite
from pathlib import Path
from statistics import fmean

import mujoco as mj

from ..metrics import rms
from ._assets import REVISION
from .assets import load_model
from .robots import Gait, RobotSim

TARGETS = (0.12, 0.22, 0.12)
STEPS = 300
NOMINAL_SPEED = 0.235


def command(
    goal: float, speed: float, integral: float, feedback: bool
) -> tuple[float, float]:
    """按目标和实测速度调整摆幅，返回无量纲倍率与新积分值 (m)。

    goal、speed (float，m/s) 分别是正向设定与滤波速度，integral (float，m)
    为累计速度误差，feedback (bool) 控制是否叠加 PI。
    """
    if not all(map(isfinite, (goal, speed, integral))) or goal <= 0:
        raise ValueError("目标速度应为正，反馈和积分值须有限")
    request = goal / NOMINAL_SPEED
    if feedback:
        error = goal - speed
        request += 1.5 * error + 3.0 * integral
    gain = min(1.4, max(0.2, request))
    # 限幅后仅允许朝解除饱和的方向继续积分。
    if feedback and (request - gain) * (goal - speed) <= 0:
        integral += (goal - speed) * RobotSim.dt
    return gain, integral


def trial(model: mj.MjModel, feedback: bool, force: float) -> dict:
    """输入 Go1 模型 model、PI 开关 feedback 与逆向力 force (float，N)。

    返回实际速度与分段误差字典。若跌倒，保留提前终止时间和已走过的轨迹统计。
    """
    sim = RobotSim(model)
    gait = Gait("go1", model)
    obs = sim.reset()
    filtered = integral = 0.0
    errors: list[float] = []
    segments = []
    fell = False
    for index, goal in enumerate(TARGETS):
        speeds = []
        for i in range(STEPS):
            # qpos 之后第一个 qvel 为世界坐标 x 速度。滤波抑制足端接触振荡。
            filtered += 0.06 * (obs[model.nq] - filtered)
            gait.gain, integral = command(goal, filtered, integral, feedback)
            push = force if index == 1 and i < 100 else 0.0
            action = gait.act(obs, (sim.data.time,))
            obs = sim.step(action, (push, 0.0, 0.0))
            speed = obs[model.nq]
            speeds.append(speed)
            errors.append(speed - goal)
            upright = 1 - 2 * (obs[4] ** 2 + obs[5] ** 2)
            if obs[2] < 0.16 or upright < 0.75:
                fell = True
                break
        segments.append(
            {
                "goal_m_s": goal,
                "mean_m_s": fmean(speeds),
                "last_second_m_s": fmean(speeds[-100:])
                if len(speeds) == STEPS
                else None,
                "rmse_m_s": rms(errors[-len(speeds) :]),
                "steps": len(speeds),
            }
        )
        if fell:
            break
    return {
        "feedback": feedback,
        "force_n": force,
        "fell": fell,
        "elapsed_s": len(errors) * sim.dt,
        "velocity_rmse_m_s": rms(errors),
        "lateral_end_m": obs[1],
        "segments": segments,
    }


def run(directory: Path) -> dict:
    """核验 directory (Path，本地模型目录) 后，返回两种外力下的配对开发结果。"""
    model = load_model("go1", directory)
    return {
        "split": "dev",
        "engine": mj.__version__,
        "menagerie": REVISION,
        "dt_s": RobotSim.dt,
        "nominal_speed_m_s": NOMINAL_SPEED,
        "trials": [
            trial(model, feedback, force)
            for force in (0.0, -2.0)
            for feedback in (False, True)
        ],
    }


def main() -> None:
    """从命令行读取本地资源目录，将结果打印或保存到新 JSON 文件，无返回值。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    result = json.dumps(run(args.models), indent=2, allow_nan=False)
    if args.out is None:
        print(result)
    else:
        with args.out.open("x", encoding="utf-8") as file:
            print(result, file=file)


if __name__ == "__main__":
    main()
