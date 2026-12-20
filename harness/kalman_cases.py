"""倒立摆 KF 整定与独立验证的配对初态、物理参数和扰动。"""

from __future__ import annotations

import json
from dataclasses import replace
from math import radians
from random import Random

from robot_control_lab.cases import Scenario

from .estimation_cases import Sample, registration
from .servo_cases import Start, Trial
from .servo_tune import ROOT

SPEC = ROOT / "configs/kalman-qr-v1.json"
FREEZE = ROOT / "configs/kalman-qr-selected.json"
APPROVAL = ROOT / "configs/kalman-qr-approval.json"


def settings() -> dict:
    """无入参。核对开发、保留组随机源的区分和三轮预算，返回配置字典。"""
    cfg = json.loads(SPEC.read_bytes())
    dev, hold = cfg["dev"], cfg["holdout"]
    ranges = [
        set(range(s["sensor"], s["sensor"] + 2 * s["pairs"])) for s in (dev, hold)
    ]
    if dev["initial"] == hold["initial"] or not ranges[0].isdisjoint(ranges[1]):
        raise ValueError("整定和保留工况重复")
    design = cfg["design"]
    if (
        len(design["force_std_N"]) != 3
        or len(design["impulse_weights"]) != 3
        or cfg["groups"] != list(registration()["groups"])
    ):
        raise ValueError("整定预算或工况类别不符")
    return cfg


def plan(split: str) -> tuple[Sample, ...]:
    """输入分组 split（dev 或 holdout），返回按镜像块和工况排列的样本元组。"""
    if split not in ("dev", "holdout"):
        raise ValueError("未知工况集")
    cfg = settings()
    spec = cfg[split]
    rng = Random(spec["initial"])
    levels = registration()["groups"]
    samples = []
    for block in range(spec["pairs"]):
        fraction = (block + rng.uniform(0.1, 0.9)) / spec["pairs"]
        initial = (
            rng.uniform(-0.12, 0.12),
            rng.uniform(-0.14, 0.14),
            radians(3 + 11 * fraction),
            rng.uniform(-0.14, 0.14),
        )
        for side in (1, -1):
            seed = spec["sensor"] + 2 * block + int(side < 0)
            state = tuple(side * x for x in initial)
            plant = Start(0, 1.0, 1.0, state)
            for group, noise in levels.items():
                case = Scenario(
                    "cartpole",
                    seed,
                    "noise" if noise else "nominal",
                    noise=noise,
                    split="dev" if split == "dev" else "test",
                )
                model = plant
                if group == "changed":
                    mass = 1 + 0.12 * (-1) ** block
                    length = 1 + 0.10 * (-1) ** (block // 2)
                    case = replace(case, group="parameters", scale=mass)
                    model = replace(plant, scale=mass, length_scale=length)
                if group == "pulse":
                    # 与初始倾角的相对方向每四块反转，和四档幅值交叉。
                    force = side * (-1) ** (block // 4) * cfg["pulses_N"][block % 4]
                    case = replace(case, group="disturbance", pulse=force / 4)
                samples.append(Sample(block, group, Trial(case, model)))
    return tuple(samples)
