"""带噪声 MPC 的分组、成本参数和输入检查，复用原来的物理模型与估计器。"""

from __future__ import annotations

import json
from dataclasses import asdict, replace
from functools import lru_cache
from pathlib import Path
from random import Random

from robot_control_lab.cart_filter import DEFAULT_FORCE_STD
from robot_control_lab.mpc import Tuning

from .clean_study import digest
from .feedback_cases import NoiseCase
from .feedback_study import LOCK, _inputs, policies
from .servo_tune import ROOT

GROUPS = ("both", "pulse", "mismatch", "sensor", "motor", "slew")
SPLITS = {"dev": (82961000, 40), "validation": (83061000, 192)}
# 顺序为车位、车速、摆角、角速度。固定 R=1 作为代价单位，只调相对比例。
STATIC = {
    "s1": Tuning(12, (145, 4, 590, 0.1), slew_cost=1.0),
    "position": Tuning(12, (444, 26.4, 2000, 0.094), slew_cost=5),
    "quiet": Tuning(12, (166, 0.125, 1032, 0.0084), slew_cost=1.902),
    "velocity": Tuning(12, (291, 50, 2000, 0.0084), slew_cost=4.578),
    "moderate": Tuning(12, (382, 50, 2000, 0.092), slew_cost=3.758),
    "responsive": Tuning(12, (387, 50, 2000, 0.092), slew_cost=2.892),
}


def schedule(split: str) -> list[tuple[str, NoiseCase]]:
    """输入批次 split（dev 或 validation），返回按种子排列的组名、工况列表。"""
    first, size = SPLITS[split]
    output: list[tuple[str, NoiseCase]] = []
    for index in range(size):
        seed = first + index
        rng = Random(seed)
        sign = (-1) ** index
        case = NoiseCase(seed, sign * rng.uniform(4, 18))
        pulse = rng.choice((-1, 1)) * rng.uniform(1.4, 3.8)
        mass = 1 + rng.choice((-1, 1)) * rng.uniform(0.05, 0.15)
        length = 1 + rng.choice((-1, 1)) * rng.uniform(0.05, 0.15)
        # 限差组只在硬件可行的小角度起步，避免把起步倒杆误判成稳态问题。
        limited = replace(case, angle_deg=sign * rng.uniform(4, 10), slew=2.0)
        batch = (
            case,
            replace(case, pulse=pulse),
            replace(case, mass=mass, length=length),
            replace(case, motor=0),
            replace(case, scale=0),
            limited,
        )
        output.extend(zip(GROUPS, batch, strict=True))
    return output


@lru_cache(maxsize=1)
def baselines() -> dict[str, Tuning | dict]:
    """无入参。核对滤波及控制器的冻结清单，返回三项对照的配置字典。"""
    frozen = json.loads(LOCK.read_bytes())
    if frozen != dict(force_std=DEFAULT_FORCE_STD, files=_inputs()):
        raise ValueError("原卡尔曼滤波输入已变化")
    path = ROOT / "robot_control_lab/impact_filter.py"
    known = "d6493a1ac321b946437c4077fcb62635c4841c0734cd1550e87a95d67ea13e6d"
    if digest(path) != known:
        raise ValueError("高频冲击处理已变化")
    return policies()


def definitions() -> dict:
    """无入参。返回可复算的参数、样本划分与模型摘要，供开发和复验共同检查。"""
    paths = [
        LOCK,
        ROOT / "robot_control_lab/impact_filter.py",
        Path(__file__).resolve(),
    ]
    return {
        "files": {p.relative_to(ROOT).as_posix(): digest(p) for p in paths},
        "splits": SPLITS,
        "static": {k: asdict(v) for k, v in STATIC.items()},
    }
