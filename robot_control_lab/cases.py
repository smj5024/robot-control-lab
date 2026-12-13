"""提前登记物理偏差、外部激励和随机种子。"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

TASKS = ("motor", "rover", "rotor", "cartpole")
GROUPS = ("nominal", "noise", "parameters", "disturbance")
SPLITS = {"train": 10000, "dev": 20000, "test": 30000}


@dataclass(frozen=True)
class Scenario:
    """单次试验。variant 选轨迹，scale 为模型比例，延时按控制拍计。"""

    task: str
    seed: int
    group: str = "nominal"
    variant: int = 0
    scale: float = 1.0
    noise: float = 0.0
    bias: float = 0.0
    sensor_delay: int = 0
    actuator_delay: int = 0
    pulse: float = 0.0
    split: str = "dev"

    def __post_init__(self) -> None:
        """检查有限参数、延时拍数及数据集名称。"""
        if self.split not in SPLITS or type(self.seed) is not int:
            raise ValueError("数据集或种子无效")
        if not all(map(isfinite, (self.scale, self.noise, self.bias, self.pulse))):
            raise ValueError("仿真参数必须是有限数")
        if self.scale <= 0 or self.noise < 0 or abs(self.pulse) > 1:
            raise ValueError("模型比例、噪声或脉冲越界")
        for delay in (self.sensor_delay, self.actuator_delay):
            if type(delay) is not int or delay < 0:
                raise ValueError("延时应为非负整数拍")


def build_cases(task: str, split: str) -> tuple[Scenario, ...]:
    """按模型名和 train/dev/test 分组生成 4 类各 6 个独立工况。"""
    if task not in TASKS or split not in SPLITS:
        raise ValueError("未知模型或数据集")
    cases = []
    offset = {"train": -0.025, "dev": 0.025, "test": 0.0}[split]
    for index, group in enumerate(GROUPS):
        for variant in range(6):
            sign = 1 if variant % 2 == 0 else -1
            level = variant // 2
            seed = SPLITS[split] + index * 100 + variant
            scale = 1.0 + offset
            if group == "parameters":
                scale = 1 + sign * (0.06 + 0.06 * level + offset / 2)
            noisy = group == "noise"
            cases.append(
                Scenario(
                    task=task,
                    seed=seed,
                    group=group,
                    variant=variant,
                    split=split,
                    scale=scale,
                    noise=(0.001 + level * 0.0005) if noisy else 0.0,
                    bias=sign * 0.0003 if noisy and level else 0.0,
                    sensor_delay=int(noisy and level == 2),
                    actuator_delay=int(group == "disturbance" and level == 2),
                    pulse=sign * (0.3 + level * 0.3) if group == "disturbance" else 0,
                )
            )
    return tuple(cases)
