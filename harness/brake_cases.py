"""登记制动 MPC 工况，排除历次登记和上一次仓库外诊断。"""

from __future__ import annotations

import json
from itertools import product
from math import radians
from random import Random

from robot_control_lab.brake_mpc import BrakeConfig
from robot_control_lab.cases import Scenario

from . import jitter_cases as previous
from . import mpc_cases, recovery_cases
from .estimation_cases import Sample, registration
from .innovation_cases import _seeds
from .servo_cases import Start, Trial
from .servo_tune import ROOT

SPEC = ROOT / "configs/brake-v1.json"
COUNTS = {"dev": 96, "replica": 128, "holdout": 224}


def settings() -> dict:
    """无入参。返回已检查样本量、候选范围与种子隔离的实验字典。"""
    cfg = json.loads(SPEC.read_bytes())
    ref = previous.settings()
    if cfg["id"] != "cart-brake-v1" or any(
        cfg[k] != ref[k] for k in ("groups", "pulses_N")
    ):
        raise ValueError("倒立摆 MPC 的工况定义不符")
    used = previous._historical_seeds() | {ref["bootstrap"]["seed"]}
    for key in ("dev", "holdout"):
        used.update(_seeds(ref[key]))
    used.update((5750031, 5750531, 9538031, 9538032))
    used.update(range(5750100, 5750196))
    used.update(range(5750600, 5750856))
    mpc = mpc_cases.settings()
    for batch in mpc_cases.COUNTS:
        used.update(_seeds(mpc[batch]))
        used.add(mpc[batch]["bootstrap"])
    recovery = recovery_cases.settings()
    for batch in recovery_cases.COUNTS:
        used.update(_seeds(recovery[batch]))
        used.add(recovery[batch]["bootstrap"])
    for key, count in COUNTS.items():
        spec = cfg[key]
        seeds = _seeds(spec)
        seed = spec["bootstrap"]
        if type(seed) is not int or seed < 0 or seed in seeds:
            raise ValueError("重采样种子无效或重复")
        seeds.add(seed)
        if spec["pairs"] != count or used & seeds:
            raise ValueError("工况数不符或有重复种子")
        used.update(seeds)
    if not 1 <= len(cfg["rounds"]) <= 3:
        raise ValueError("最多三轮候选")
    for i, items in enumerate(cfg["rounds"], 1):
        if not 1 <= len(items) <= 3 or list(items) != [
            f"b{i}{j + 1}" for j in range(len(items))
        ]:
            raise ValueError("每轮最多三项，须按顺序编号")
        for params in items.values():
            BrakeConfig(**params)
    return cfg


def plan(split: str) -> tuple[Sample, ...]:
    """给定 split 批次名，按原六类工况生成成对的新 Sample 元组。"""
    if split not in COUNTS:
        raise ValueError("未知回中实验批次")
    cfg = settings()
    spec = cfg[split]
    levels = registration()["groups"]
    rng = Random(spec["initial"])
    forces = [s * n for s, n in product((1, -1), cfg["pulses_N"])]
    scales = list(product((0.88, 1.12), (0.90, 1.10))) * 2
    samples = []
    for block in range(spec["pairs"]):
        i = block % 8
        if i == 0:
            rng.shuffle(forces)
            rng.shuffle(scales)
        frac = (block + rng.uniform(0.1, 0.9)) / spec["pairs"]
        initial = (
            rng.uniform(-0.12, 0.12),
            rng.uniform(-0.14, 0.14),
            radians(3 + 11 * frac),
            rng.uniform(-0.14, 0.14),
        )
        for j, side in enumerate((1, -1)):
            seed = spec["sensor"] + 2 * block + j
            state = tuple(side * x for x in initial)
            for group, noise in levels.items():
                kind = "noise" if noise else "nominal"
                mass = length = 1.0
                pulse = 0.0
                if group == "changed":
                    kind = "parameters"
                    mass, length = scales[i]
                elif group == "pulse":
                    kind = "disturbance"
                    pulse = side * forces[i] / 4
                case = Scenario(
                    "cartpole",
                    seed,
                    kind,
                    scale=mass,
                    noise=noise,
                    pulse=pulse,
                    split="test" if split == "holdout" else "dev",
                )
                trial = Trial(case, Start(0, mass, length, state))
                samples.append(Sample(block, group, trial))
    return tuple(samples)
