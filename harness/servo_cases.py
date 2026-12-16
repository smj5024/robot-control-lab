"""倒立摆专用的新初态和因子组合。开发、保留随机源互不重叠。"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from math import radians
from random import Random

from robot_control_lab.cases import GROUPS, Scenario
from robot_control_lab.core import Controller, Vector
from robot_control_lab.models.cartpole import CartPole
from robot_control_lab.observer import CartObserver
from robot_control_lab.precision_study import _position
from robot_control_lab.simulation import Simulator
from robot_control_lab.study import episode


@dataclass(frozen=True)
class Start(CartPole):
    """带四维起点 state 的倒立摆，质量和长度倍率由父类分别处理。"""

    state: Vector = (0.0, 0.0, 0.0, 0.0)

    @property
    def initial(self) -> Vector:
        """返回位置、速度、杆角、角速度，单位 m、m/s、rad、rad/s。"""
        return self.state


@dataclass(frozen=True)
class Trial:
    """case 保存激励和随机源，plant 保存初态及独立的质量、杆长。"""

    case: Scenario
    plant: Start

    def describe(self) -> dict:
        """返回可用于复现实验的工况和被控对象参数字典。"""
        return asdict(self)

    def run(self, policy: Controller, name: str) -> dict:
        """对控制器 policy 用名字 name 独立跑一回合，返回含位置误差的记录。"""
        sim = Simulator(self.case, plant=self.plant, estimator=CartObserver())
        return episode(sim, policy, name, metric=_position)


def plan(holdout: bool = False) -> tuple[Trial, ...]:
    """按 holdout (bool) 选择正式或开发组，返回完全配对的工况元组。"""
    rng = Random(91731 if holdout else 81731)
    count = 12 if holdout else 8
    offset = 93000 if holdout else 83000
    trials = []
    for pair in range(count):
        # 在 3° 到 14° 分层采样。初始方向与外扰方向分别改变。
        angle = 3 + 11 * (pair + rng.uniform(0.1, 0.9)) / count
        start = (
            rng.uniform(-0.12, 0.12),
            rng.uniform(-0.14, 0.14),
            radians(angle),
            rng.uniform(-0.14, 0.14),
        )
        for j in (2 * pair, 2 * pair + 1):
            side = (-1) ** (j % 2)
            state = tuple(side * x for x in start)
            for i, group in enumerate(GROUPS):
                mass = length = 1.0
                noise = force = 0.0
                if group == "noise":
                    noise = (0.001, 0.0015, 0.002)[pair % 3]
                elif group == "parameters":
                    mass += 0.12 * (-1) ** (pair % 2)
                    length += 0.10 * (-1) ** ((pair // 2) % 2)
                elif group == "disturbance":
                    force = side * (-1) ** (pair % 2) * (1.8, 2.4, 3.0)[pair % 3]
                case = Scenario(
                    "cartpole",
                    offset + i * 100 + j,
                    group,
                    j % 6,
                    scale=mass,
                    noise=noise,
                    pulse=force / 4,
                    split="test" if holdout else "dev",
                )
                trials.append(Trial(case, Start(case.variant, mass, length, state)))
    return tuple(trials)
