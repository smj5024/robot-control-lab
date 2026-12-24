"""登记恢复后噪声诊断，使用未参与历史研究的开发工况。"""

from __future__ import annotations

import json
from dataclasses import replace
from itertools import product
from math import radians
from random import Random

from robot_control_lab.cases import Scenario

from . import brake_cases, mpc_cases, recovery_cases
from . import jitter_cases as previous
from .estimation_cases import Sample, registration
from .innovation_cases import _seeds
from .servo_cases import Start, Trial
from .servo_tune import ROOT

SPEC = ROOT / "configs/stability-v1.json"


def settings() -> dict:
    """无入参。核对历次随机源和两组噪声强度，返回开发配置字典。"""
    cfg = json.loads(SPEC.read_bytes())
    ref = previous.settings()
    levels = registration()["groups"]
    if (
        cfg["id"] != "cart-stability-v1"
        or cfg["pulses_N"] != ref["pulses_N"]
        or not levels["pulse"] == cfg["noise"] == levels["noise15"]
        or cfg["windows"] != [8, 15, 45]
        or cfg["horizons"] != [1, 4]
        or cfg["resamples"] != 4000
        or cfg["dev"]["pairs"] != 240
    ):
        raise ValueError("开发诊断登记不符")
    used = previous._historical_seeds() | {ref["bootstrap"]["seed"]}
    for key in ("dev", "holdout"):
        used.update(_seeds(ref[key]))
    used.update((5750031, 5750531, 9538031, 9538032))
    used.update(range(5750100, 5750196))
    used.update(range(5750600, 5750856))
    for study in (mpc_cases, recovery_cases, brake_cases):
        past = study.settings()
        for batch in study.COUNTS:
            used.update(_seeds(past[batch]))
            used.add(past[batch]["bootstrap"])
    spec = cfg["dev"]
    seeds = _seeds(spec)
    seed = spec["bootstrap"]
    if type(seed) is not int or seed < 0 or seed in seeds or used & (seeds | {seed}):
        raise ValueError("开发随机源无效或重复")
    return cfg


def plan() -> tuple[Sample, ...]:
    """无入参。返回外力样本元组，每个镜像块成对抽取初态与反向激励。"""
    cfg = settings()
    spec = cfg["dev"]
    rng = Random(spec["initial"])
    forces = [s * n for s, n in product((1, -1), cfg["pulses_N"])]
    samples = []
    for block in range(spec["pairs"]):
        i = block % 8
        if i == 0:
            rng.shuffle(forces)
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
            case = Scenario(
                "cartpole",
                seed,
                "disturbance",
                noise=cfg["noise"],
                pulse=side * forces[i] / 4,
                split="dev",
            )
            trial = Trial(case, Start(0, 1.0, 1.0, state))
            samples.append(Sample(block, "pulse", trial))
    return tuple(samples)


def quiet(sample: Sample) -> Sample:
    """由外力样本 sample 返回同初态、同测量随机源的无外力对照。"""
    t = sample.trial
    case = replace(t.case, group="noise", pulse=0.0)
    return Sample(sample.block, "noise15", Trial(case, t.plant))
