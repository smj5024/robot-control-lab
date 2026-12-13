"""用标准库执行冻结的 PPO/SAC 控制器，加载时检查参数和通道。"""

from __future__ import annotations

import json
from dataclasses import dataclass
from hashlib import sha256
from math import isfinite, tanh
from pathlib import Path
from typing import Any

from .core import Channel, Vector


def digest(data: dict[str, Any]) -> str:
    """计算可复现的摘要。参数 data (dict) 为快照内容，返回十六进制 str。"""
    body = json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return sha256(body.encode()).hexdigest()


def _vector(values: Vector | list[float], size: int) -> Vector:
    """检查 values (数值序列) 的长度 size (int)，返回有限的浮点元组。"""
    if len(values) != size or any(
        type(x) not in (int, float) or not isfinite(x) for x in values
    ):
        raise ValueError(f"需要 {size} 个有限实数")
    return tuple(float(x) for x in values)


@dataclass(frozen=True)
class Layout:
    """记录训练和推理共用的信号顺序。

    参数及属性 states、targets、actions 均为 Channel 元组，单位随通道保存。
    """

    states: tuple[Channel, ...]
    targets: tuple[Channel, ...]
    actions: tuple[Channel, ...]

    def encode(self, observation: Vector, target: Vector) -> Vector:
        """将 observation (观测元组) 与 target (目标元组) 映射为无量纲元组。"""
        inputs = _vector(observation, len(self.states)) + _vector(
            target, len(self.targets)
        )
        return tuple(
            max(-1.0, min(1.0, 2.0 * (x - c.low) / (c.high - c.low) - 1.0))
            for x, c in zip(inputs, self.states + self.targets, strict=True)
        )

    def decode(self, action: Vector) -> Vector:
        """将 action (归一化浮点元组) 映射为各轴对应物理单位的请求值元组。"""
        return tuple(
            c.low + (max(-1.0, min(1.0, x)) + 1.0) * (c.high - c.low) * 0.5
            for x, c in zip(action, self.actions, strict=True)
        )


@dataclass(frozen=True)
class Dense:
    """一个全连接层。参数及属性 weight 为逐输出的权重行元组，bias 为偏置元组。"""

    weight: tuple[Vector, ...]
    bias: Vector

    def forward(self, x: Vector) -> Vector:
        """接收输入 x (浮点元组)，返回各输出通道的线性组合元组。"""
        return tuple(
            sum(w * v for w, v in zip(row, x, strict=True)) + offset
            for row, offset in zip(self.weight, self.bias, strict=True)
        )


@dataclass(frozen=True)
class FrozenPolicy:
    """确定性策略。每次加载都固定训练时的通道顺序、量纲和模型参数。

    参数及属性 task、method (str) 标识任务和算法，seed、steps、selected_step
    (int) 为种子、总步数和选中步数。sha256 (str) 绑定配置和权重。
    layout (Layout) 保存通道，layers 为三个 Dense 层组成的元组。
    """

    task: str
    method: str
    seed: int
    steps: int
    selected_step: int
    sha256: str
    layout: Layout
    layers: tuple[Dense, ...]

    def reset(self) -> None:
        """开始新回合。前馈网络无内部记忆，无参数、无返回值。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """从 observation (观测元组)、target (目标元组) 计算动作元组。

        使用训练时的单位。PPO 输出限幅后的均值，SAC 均值经 tanh 映射。
        """
        x = self.layout.encode(observation, target)
        for layer in self.layers[:-1]:
            x = tuple(map(tanh, layer.forward(x)))
        y = self.layers[-1].forward(x)
        normalized = tuple(map(tanh, y)) if self.method == "sac" else y
        return self.layout.decode(normalized)


def _channels(rows: list[dict[str, Any]]) -> tuple[Channel, ...]:
    """读取 rows (通道字典列表)，返回按模型输入顺序排列的 Channel 元组。"""
    channels = tuple(Channel(**row) for row in rows)
    if len({c.name for c in channels}) != len(channels):
        raise ValueError("通道名重复")
    if any(
        not c.name or not isfinite(c.high - c.low) or c.high <= c.low for c in channels
    ):
        raise ValueError("通道名或上下限无效")
    return channels


def policy_from_data(data: dict[str, Any]) -> FrozenPolicy:
    """验证 data (JSON 对象) 的摘要、维度和层数，返回 FrozenPolicy。"""
    payload = {k: v for k, v in data.items() if k not in ("sha256", "training_seconds")}
    if data.get("sha256") != digest(payload):
        raise ValueError("策略 SHA-256 校验失败")
    if data.get("format") != "sb3-tanh-v1" or data.get("method") not in ("ppo", "sac"):
        raise ValueError("未知的策略格式")
    if not all(type(data[k]) is int for k in ("seed", "steps", "selected_step")):
        raise ValueError("训练参数必须是整数")
    if not 0 < data["selected_step"] <= data["steps"] or data["seed"] < 0:
        raise ValueError("选模步数或种子无效")

    specs = data["layout"]
    layout = Layout(*(_channels(specs[k]) for k in ("states", "targets", "actions")))
    if not layout.states or not layout.actions or len(data["layers"]) != 3:
        raise ValueError("策略输入、输出或层数无效")
    size = len(layout.states) + len(layout.targets)
    layers = []
    for raw in data["layers"]:
        weights = tuple(_vector(row, size) for row in raw["weight"])
        if not weights:
            raise ValueError("权重不能为空")
        size = len(weights)
        layers.append(Dense(weights, _vector(raw["bias"], size)))
    if size != len(layout.actions):
        raise ValueError("输出维度与执行器数不符")
    return FrozenPolicy(
        data["task"],
        data["method"],
        data["seed"],
        data["steps"],
        data["selected_step"],
        data["sha256"],
        layout,
        tuple(layers),
    )


def load_policy(path: Path) -> FrozenPolicy:
    """从 path (Path，冻结策略 JSON) 创建 FrozenPolicy。只需 Python 标准库。"""
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("策略文件应为 JSON 对象")
    try:
        return policy_from_data(data)
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError("策略文件缺少字段或字段类型错误") from exc
