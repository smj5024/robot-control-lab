"""登记倒立摆估计开发组。固定 LQR 8，按镜像初态和同一串噪声配对。"""

from __future__ import annotations

import json
from dataclasses import dataclass
from hashlib import sha256
from math import isclose, radians
from random import Random

from robot_control_lab.cases import Scenario
from robot_control_lab.core import Vector
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Sensor, Simulator

from .servo_cases import Start, Trial
from .servo_tune import DEV, ROOT, build, load

SPEC = ROOT / "configs/cart-estimation-dev-v1.json"
NOISY = ("noise10", "noise15", "noise20")


def registration() -> dict:
    """无入参。核对登记文件和原整定配置的 LF 摘要，返回开发组配置字典。"""
    content = SPEC.read_text(encoding="utf8").encode()
    expected = "23d78637dea1ced074df83f7a9ba61f18693aa085dab656e72e0e4f6038ac15c"
    if sha256(content).hexdigest() != expected:
        raise ValueError("估计实验登记已改变，请另建版本")
    data = json.loads(content)
    if (
        sha256(DEV.read_text(encoding="utf8").encode()).hexdigest()
        != data["servo_lf_sha256"]
    ):
        raise ValueError("原始 LQR 参数登记被改动")
    return data


def fixed_lqr() -> MatrixLQR:
    """无入参。复核源码、选中编号及四维反馈系数，返回原 LQR 8 实例。"""
    spec = registration()
    selected = load()["selected"]["lqr"]
    policy = build(selected)
    if not isinstance(policy, MatrixLQR) or selected["index"] != spec["lqr_index"]:
        raise ValueError("控制器与 LQR 8 不符")
    for k, force in zip(policy.gain, selected["force_row"], strict=True):
        if not isclose(-k, force, abs_tol=1e-9, rel_tol=1e-9):
            raise ValueError("反馈增益与原登记不符")
    return policy


@dataclass(frozen=True)
class Sample:
    """一条开发工况。block 为镜像块编号，group 区分噪声档，trial 存物理输入。"""

    block: int
    group: str
    trial: Trial

    @property
    def key(self) -> str:
        """无入参。返回组名与种子组成的唯一标识字符串。"""
        return f"{self.group}-{self.trial.case.seed}"


def plan() -> tuple[Sample, ...]:
    """无入参。返回新开发组工况元组，同初态的六组复用同一标准化噪声。"""
    cfg = registration()
    rng = Random(cfg["start_rng"])
    samples = []
    for block in range(cfg["pairs"]):
        angle = 3 + 11 * (block + rng.uniform(0.1, 0.9)) / cfg["pairs"]
        positive = (
            rng.uniform(-0.12, 0.12),
            rng.uniform(-0.14, 0.14),
            radians(angle),
            rng.uniform(-0.14, 0.14),
        )
        sign = (-1) ** (block % 2)
        for side in (1, -1):
            state = tuple(side * x for x in positive)
            seed = cfg["measurement_seed"] + 2 * block + int(side < 0)
            for group, noise in cfg["groups"].items():
                mass = length = 1.0
                kind = "noise" if noise else "nominal"
                pulse = 0.0
                if group == "changed":
                    kind = "parameters"
                    mass += 0.12 * sign
                    length += 0.10 * (-1) ** ((block // 2) % 2)
                if group == "pulse":
                    kind = "disturbance"
                    # 物理模型把归一化的脉冲乘 4 换成牛顿。
                    pulse = side * sign * 2.4 / 4
                case = Scenario(
                    "cartpole", seed, kind, scale=mass, noise=noise, pulse=pulse
                )
                trial = Trial(case, Start(0, mass, length, state))
                samples.append(Sample(block, group, trial))
    return tuple(samples)


class IdealChannels(Sensor):
    """诊断用传感器。trial 提供量程和随机源，axes 是关闭噪声的通道下标。"""

    def __init__(self, trial: Trial, axes: tuple[int, ...]) -> None:
        """按工况 trial 和下标元组 axes 初始化，仅供单因素对照。"""
        super().__init__(trial.plant.states, trial.case)
        if trial.case.sensor_delay or trial.case.bias:
            raise ValueError("此对照只适用于无偏置、无延时的测量")
        self.axes = axes

    def read(self, state: Vector) -> Vector:
        """传入四维状态 state，仍抽完四个噪声，返回只消除指定噪声的测量。"""
        measured = list(super().read(state))
        for axis in self.axes:
            measured[axis] = state[axis]
        return tuple(measured)


class NoiseProbe(Simulator):
    """保持原仿真时序和 CartObserver，仅将诊断通道的传感器理想化。"""

    def __init__(self, trial: Trial, axes: tuple[int, ...]) -> None:
        """接收开发工况 trial 与理想通道下标元组 axes，不修改原对象。"""
        from robot_control_lab.observer import CartObserver

        super().__init__(trial.case, plant=trial.plant, estimator=CartObserver())
        self.trial = trial
        self.axes = axes

    def _sample(self, applied: Vector | None = None) -> tuple[Vector, Vector]:
        """传入上一拍实加力 applied（N）或首拍 None，返回观测和目标元组。"""
        if self.index == 0:
            self.sensor = IdealChannels(self.trial, self.axes)
        return super()._sample(applied)
