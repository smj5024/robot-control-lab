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
        if not isinstance(self.task, str) or not self.task.strip():
            raise ValueError("任务名称必须非空")
        if self.group not in GROUPS:
            raise ValueError("未登记的工况分组")
        if type(self.variant) is not int or not 0 <= self.variant < 6:
            raise ValueError("变体须为 0 到 5 的整数")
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
            # 同组所有轨迹用相同强度，延迟、偏置与轮胎打滑单独诊断。
            seed = SPLITS[split] + TASKS.index(task) * 1000 + index * 100 + variant
            scale = 1.0 + offset + (0.12 if group == "parameters" else 0.0)
            cases.append(
                Scenario(
                    task=task,
                    seed=seed,
                    group=group,
                    variant=variant,
                    scale=scale,
                    noise=0.0015 if group == "noise" else 0.0,
                    pulse=0.6 if group == "disturbance" else 0.0,
                    split=split,
                )
            )
    return tuple(cases)
