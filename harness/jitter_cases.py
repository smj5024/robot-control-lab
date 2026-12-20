"""登记推力抖动实验的新初态、传感器噪声与物理扰动，隔离开发和保留组。"""

from __future__ import annotations

import json
from itertools import product
from math import radians
from random import Random

from robot_control_lab.cases import Scenario, build_cases
from robot_control_lab.precision_study import cases as precision_cases
from robot_control_lab.study import SEEDS

from .estimation_cases import Sample, registration
from .innovation_cases import _seeds
from .innovation_cases import settings as innovation_settings
from .kalman_cases import settings as fixed_settings
from .servo_cases import Start, Trial
from .servo_cases import plan as servo_plan
from .servo_score import _SEED as SERVO_BOOTSTRAP
from .servo_tune import ROOT

SPEC = ROOT / "configs/jitter-v1.json"
_PAIRS = {"dev": 32, "holdout": 128}


def _historical_seeds() -> set[int]:
    """无入参。只读历次倒立摆登记，返回初态、测量、训练与重采样种子集合。"""
    # servo-v1 把初态种子直接写在工况函数内。只生成工况，不启动旧版控制循环。
    used = {81731, 91731, SERVO_BOOTSTRAP, *SEEDS}
    for held in (False, True):
        used.update(t.case.seed for t in servo_plan(held))
    for split in ("train", "dev", "test"):
        used.update(c.seed for c in build_cases("cartpole", split))
    used.update(c.seed for c, _ in precision_cases(True))

    first = registration()
    used.update((first["start_rng"], first["bootstrap"]["seed"]))
    start = first["measurement_seed"]
    used.update(range(start, start + 2 * first["pairs"]))
    for previous in (fixed_settings(), innovation_settings()):
        used.add(previous["bootstrap"]["seed"])
        for split in _PAIRS:
            used.update(_seeds(previous[split]))
    return used


def settings() -> dict:
    """无入参。返回核对过的登记字典，拒绝更改工况规模、外力或复用随机源。"""
    cfg = json.loads(SPEC.read_bytes())
    if cfg["id"] != "cart-jitter-v1" or cfg["groups"] != list(registration()["groups"]):
        raise ValueError("推力抖动实验编号或分组不符")
    if cfg["pulses_N"] != [1.2, 1.9, 2.5, 3.1]:
        raise ValueError("推力抖动实验需使用登记的四档外力")
    used = _historical_seeds()
    for split, pairs in _PAIRS.items():
        if cfg[split]["pairs"] != pairs:
            raise ValueError("镜像块数量不符")
        seeds = _seeds(cfg[split])
        if not used.isdisjoint(seeds):
            raise ValueError("开发组、保留组或历史随机源重复")
        used.update(seeds)
    seed, draws = cfg["bootstrap"]["seed"], cfg["bootstrap"]["draws"]
    if type(seed) is not int or seed < 0 or seed in used:
        raise ValueError("重采样种子无效或重复")
    if type(draws) is not int or draws != 4000:
        raise ValueError("需按镜像块重采样 4000 次")
    return cfg


def plan(split: str) -> tuple[Sample, ...]:
    """输入分组名 split（dev 或 holdout），返回按镜像块、方向和工况排序的样本元组。"""
    if split not in _PAIRS:
        raise ValueError("未知工况集")
    cfg = settings()
    spec = cfg[split]
    subset = "dev" if split == "dev" else "test"
    levels = registration()["groups"]
    rng = Random(spec["initial"])
    samples = []

    # 每八个相邻倾角层内，四档水平力各覆盖两个相对方向，四种参数组合各两次。
    forces = [sign * n for sign, n in product((1, -1), cfg["pulses_N"])]
    scales = list(product((0.88, 1.12), (0.90, 1.10))) * 2
    for block in range(spec["pairs"]):
        i = block % 8
        if i == 0:
            rng.shuffle(forces)
            rng.shuffle(scales)
        fraction = (block + rng.uniform(0.1, 0.9)) / spec["pairs"]
        initial = (
            rng.uniform(-0.12, 0.12),
            rng.uniform(-0.14, 0.14),
            radians(3 + 11 * fraction),
            rng.uniform(-0.14, 0.14),
        )
        # 同一初态的六类工况共用测量随机源，镜像侧使用相邻的独立种子。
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
                    # 仿真器在第 2 秒起施加 4 拍外力，模型将归一化输入乘 4 还原为 N。
                    kind = "disturbance"
                    pulse = side * forces[i] / 4
                case = Scenario(
                    "cartpole",
                    seed,
                    kind,
                    scale=mass,
                    noise=noise,
                    pulse=pulse,
                    split=subset,
                )
                trial = Trial(case, Start(0, mass, length, state))
                samples.append(Sample(block, group, trial))
    return tuple(samples)
