"""隔离倒立摆独立 MPC的开发与独立复验随机源。"""

from __future__ import annotations

import json
from itertools import product
from math import radians
from random import Random

from robot_control_lab.cases import Scenario

from . import (
    brake_cases,
    gated_cases,
    mpc_cases,
    phase_cases,
    recovery_cases,
    stability_cases,
    stability_fallback,
)
from .estimation_cases import Sample, registration
from .innovation_cases import _seeds
from .servo_cases import Start, Trial
from .servo_tune import ROOT

SPEC = ROOT / "configs/free-mpc-v1.json"
COUNTS = {"dev": 160, "validation": 256}


def settings() -> dict:
    """无入参。返回经过工况定义与逐组种子隔离检查的登记字典。"""
    cfg = json.loads(SPEC.read_bytes())
    prev = phase_cases.settings()
    if cfg["id"] != "cart-free-mpc-v1" or any(
        cfg[k] != prev[k] for k in ("noise", "pulses_N", "resamples")
    ):
        raise ValueError("独立 MPC工况定义不符")
    last = gated_cases.settings()
    past = [prev[k] for k in phase_cases.COUNTS]
    past.extend(last[k] for k in gated_cases.COUNTS)
    past.extend(
        [
            stability_cases.settings()["dev"],
            json.loads(stability_fallback.SPEC.read_bytes())["dev"],
        ]
    )
    for module in (mpc_cases, recovery_cases, brake_cases):
        plan_data = module.settings()
        past.extend(plan_data[k] for k in module.COUNTS)
    used = stability_cases.previous._historical_seeds()
    jitter = stability_cases.previous.settings()
    used.add(jitter["bootstrap"]["seed"])
    for split in ("dev", "holdout"):
        used.update(_seeds(jitter[split]))
    for batch in past:
        used.update(_seeds(batch) | {batch["bootstrap"]})
    for key, n in COUNTS.items():
        spec = cfg[key]
        seeds = _seeds(spec)
        b = spec["bootstrap"]
        if type(b) is not int or b in seeds or spec["pairs"] != n:
            raise ValueError("镜像块数或重采样种子无效")
        seeds.add(b)
        if min(seeds) < 60000000 or seeds & used:
            raise ValueError("必须使用未登记的新随机源")
        used.update(seeds)
    return cfg


def plan(split: str) -> tuple[Sample, ...]:
    """给定批次名 split，按原六组初态与激励生成开发样本元组。"""
    if split not in COUNTS:
        raise ValueError("未知批次")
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
                    split="dev",
                )
                trial = Trial(case, Start(0, mass, length, state))
                samples.append(Sample(block, group, trial))
    return tuple(samples)
