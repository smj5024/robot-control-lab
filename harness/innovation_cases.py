"""新息自适应 KF 的独立配对工况，按倾角分层平衡参数偏差与外力。"""

from __future__ import annotations

import json
from itertools import product
from math import isfinite, radians
from random import Random

from robot_control_lab.cases import Scenario, build_cases
from robot_control_lab.precision_study import cases as precision_cases

from .estimation_cases import Sample, registration
from .kalman_cases import settings as fixed_settings
from .servo_cases import Start, Trial
from .servo_cases import plan as servo_plan
from .servo_tune import ROOT

SPEC = ROOT / "configs/innovation-v1.json"
_SIGNS = (1, -1)


def _seeds(spec: dict) -> set[int]:
    """从分组字典 spec 返回初态和所有测量种子，拒绝重复或不完整的镜像块。"""
    start, sensor, pairs = spec["initial"], spec["sensor"], spec["pairs"]
    if any(type(x) is not int or x < 0 for x in (start, sensor, pairs)):
        raise ValueError("随机种子与镜像块数须为非负整数")
    if not pairs or pairs % 8:
        raise ValueError("镜像块须覆盖完整的四档外力和两个方向")
    sensors = set(range(sensor, sensor + 2 * pairs))
    if start in sensors:
        raise ValueError("初态和测量种子重复")
    return sensors | {start}


def settings() -> dict:
    """无入参。核对六类工况、四档脉冲及新旧随机源，返回登记字典。"""
    cfg = json.loads(SPEC.read_bytes())
    old = registration()
    if cfg["id"] != "cart-innovation-v1" or cfg["groups"] != list(old["groups"]):
        raise ValueError("实验编号或工况分组不符")
    pulses = cfg["pulses_N"]
    if (
        not isinstance(pulses, list)
        or len(pulses) != 4
        or any(
            type(x) not in (int, float) or not isfinite(x) or not 0 < x <= 4
            for x in pulses
        )
        or len(set(pulses)) != 4
    ):
        raise ValueError("外力需四档不同幅值，范围为 (0, 4] N")

    # 只读取各版的工况定义，不运行旧实验或读取历史轨迹。
    fixed = fixed_settings()
    used = _seeds(fixed["dev"]) | _seeds(fixed["holdout"])
    used.add(old["start_rng"])
    used.update(
        range(old["measurement_seed"], old["measurement_seed"] + 2 * old["pairs"])
    )
    used.update((81731, 91731))  # servo-v1 的两个初态随机源。
    for holdout in (False, True):
        used.update(t.case.seed for t in servo_plan(holdout))
    for group in ("train", "dev", "test"):
        used.update(c.seed for c in build_cases("cartpole", group))
    used.update(c.seed for c, _ in precision_cases(True))
    for split in ("dev", "holdout"):
        seeds = _seeds(cfg[split])
        if not used.isdisjoint(seeds):
            raise ValueError("开发组、保留组或历史随机源重复")
        used.update(seeds)
    return cfg


def plan(split: str) -> tuple[Sample, ...]:
    """给定 split 字符串 dev 或 holdout，返回按镜像块、方向和类别排序的工况元组。"""
    if split not in ("dev", "holdout"):
        raise ValueError("未知工况集")
    cfg = settings()
    spec = cfg[split]
    rng = Random(spec["initial"])
    levels = registration()["groups"]
    subset = "dev" if split == "dev" else "test"

    # 相邻八层内每个幅值都含同向和反向冲击，质量与杆长的四种组合各两次。
    forces = [sign * n for sign, n in product(_SIGNS, cfg["pulses_N"])]
    scales = list(product((0.88, 1.12), (0.90, 1.10))) * 2
    samples = []
    for block in range(spec["pairs"]):
        index = block % 8
        if index == 0:
            rng.shuffle(forces)
            rng.shuffle(scales)
        fraction = (block + rng.uniform(0.1, 0.9)) / spec["pairs"]
        initial = (
            rng.uniform(-0.12, 0.12),
            rng.uniform(-0.14, 0.14),
            radians(3 + 11 * fraction),
            rng.uniform(-0.14, 0.14),
        )
        for side in _SIGNS:
            seed = spec["sensor"] + 2 * block + int(side < 0)
            state = tuple(side * x for x in initial)
            for group, noise in levels.items():
                kind = "noise" if noise else "nominal"
                mass, length = 1.0, 1.0
                pulse = 0.0
                if group == "changed":
                    kind = "parameters"
                    mass, length = scales[index]
                elif group == "pulse":
                    # 公共模型将归一化值乘 4 得到 N，施力时段由 Simulator 决定。
                    kind = "disturbance"
                    pulse = side * forces[index] / 4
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
