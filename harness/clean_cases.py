"""倒立摆无噪声对照。每个控制器独立复位，使用相同物理边界和初态。"""

from __future__ import annotations

from dataclasses import dataclass
from math import radians
from random import Random

from robot_control_lab.cases import Scenario
from robot_control_lab.core import Channel, Vector
from robot_control_lab.simulation import Actuator, Simulator

from .benchmarks.cartpole import TRACK_LIMIT
from .servo_cases import Start, Trial

GROUPS = (
    "angle",
    "position",
    "velocity",
    "spin",
    "mass",
    "length",
    "pulse",
    "force",
    "slew",
    "rail",
)
COUNTS = {"smoke": 1, "dev": 8, "validation": 32}
SEEDS = {"smoke": 761_000_000, "dev": 762_000_000, "validation": 763_000_000}


@dataclass(frozen=True)
class _Track(Start):
    """在原模型每个物理子步检查轨道。rail 是轨道半宽（m），actions 是力通道。"""

    rail: float = TRACK_LIMIT
    actions: tuple[Channel] = Start.actions

    def failed(self, state: Vector) -> bool:
        """按四维状态 state 判断车位或摆角越界，返回布尔值。"""
        return abs(state[0]) > self.rail or super().failed(state)


class _Drive(Actuator):
    """无延时电机。slew 是每拍最大力差，previous 是上拍实加力，单位 N。"""

    def __init__(self, channels: tuple[Channel, ...], slew: float) -> None:
        """按单通道量程 channels 和每拍力差上限 slew（N）初始化。"""
        self.slew = slew
        super().__init__(channels)

    def reset(self) -> None:
        """无入参。清空执行器记录，新回合从 0 N 开始。"""
        super().reset()
        self.previous = 0.0

    def apply(self, request: Vector) -> Vector:
        """输入请求力单元组 request，返回同时满足幅值和力差的实加力元组（N）。"""
        (force,) = super().apply(request)
        lo, hi = self.previous - self.slew, self.previous + self.slew
        self.previous = min(hi, max(lo, force))
        self.saturated = self.saturated or self.previous != force
        return (self.previous,)


@dataclass(frozen=True)
class CleanCase:
    """工况编号 key、分组 group、镜像块 block 和配对试验 trial。

    仅向控制器公开硬件规格：限力 limit（N）、力差 slew（N/拍）、半轨 rail（m）。
    """

    key: str
    group: str
    block: int
    trial: Trial
    limit: float
    slew: float
    rail: float

    def make_sim(self) -> Simulator:
        """无入参。返回独立的公共仿真器，直接反馈无噪声测量，不接观测器。"""
        sim = Simulator(self.trial.case, plant=self.trial.plant)
        sim.actuator = _Drive(sim.plant.actions, self.slew)
        return sim


def _pair(split: str, block: int, i: int) -> tuple[CleanCase, ...]:
    """按批次 split、块号 block 和组号 i 返回一对反向工况，编号均从零开始。"""
    group = GROUPS[i]
    seed = SEEDS[split] + 2 * (block * len(GROUPS) + i)
    rng = Random(seed)
    # 每八块覆盖八档强度，档位单独洗牌。增加块数不影响已有样本。
    order = list(range(8))
    Random(SEEDS[split] + 100_000 + block // 8 * len(GROUPS) + i).shuffle(order)
    level = (order[block % 8] + rng.random()) / 8

    # 前四组一次激励一个状态，其余组以轻微偏离平衡点的状态开始。
    state: Vector = (
        rng.uniform(-0.04, 0.04),
        rng.uniform(-0.09, 0.09),
        radians(rng.uniform(6, 12)),
        radians(rng.uniform(-4, 4)),
    )
    mass = length = 1.0
    pulse = 0.0
    limit, slew, rail = 10.0, 20.0, TRACK_LIMIT
    sign = 1 if block % 2 == 0 else -1
    kind = "nominal"
    if group == "angle":
        state = (0.0, 0.0, radians(3 + 14 * level), 0.0)
    elif group == "position":
        state = (0.18 + 0.37 * level, 0.0, 0.0, 0.0)
    elif group == "velocity":
        state = (0.0, 0.35 + 0.75 * level, 0.0, 0.0)
    elif group == "spin":
        state = (0.0, 0.0, 0.0, radians(25 + 60 * level))
    elif group == "mass":
        kind = "parameters"
        mass += sign * (0.10 + 0.15 * level)
    elif group == "length":
        kind = "parameters"
        length += sign * (0.10 + 0.15 * level)
    elif group == "pulse":
        kind = "disturbance"
        # 仿真器只在第 31 至 34 拍施力，模型将比例换算为牛顿。
        pulse = sign * (1.4 + 2.4 * level) / 4
    elif group == "force":
        limit = 3 + 4 * level
    elif group == "slew":
        slew = 1 + 2 * level
    elif group == "rail":
        rail = 0.16 + 0.27 * level

    pair = []
    for offset, side in enumerate((1, -1)):
        case = Scenario(
            "cartpole", seed + offset, kind, scale=mass, pulse=side * pulse, split="dev"
        )
        plant = _Track(
            variant=0,
            scale=mass,
            length_scale=length,
            state=tuple(side * x for x in state),
            rail=rail,
            actions=(Channel("force", "N", -limit, limit),),
        )
        key = f"{split}-{group}-{block:03d}-{offset}"
        pair.append(CleanCase(key, group, block, Trial(case, plant), limit, slew, rail))
    return tuple(pair)


def plan(split: str, blocks: int | None = None) -> tuple[CleanCase, ...]:
    """按批次名 split、可选块数 blocks 返回全组镜像工况。复验仅属开发研究。"""
    if split not in COUNTS:
        raise ValueError("未知无噪声批次")
    count = COUNTS[split] if blocks is None else blocks
    if type(count) is not int or not 1 <= count <= COUNTS[split]:
        raise ValueError("块数须为正整数且不能超过该批登记数量")
    return tuple(
        case
        for block in range(count)
        for i in range(len(GROUPS))
        for case in _pair(split, block, i)
    )
