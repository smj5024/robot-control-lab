"""用 CPU 上的配对扰动搜索学习四参数残差，冻结后回到独立的物理工况。"""

from __future__ import annotations

import argparse
import json
from collections.abc import Callable
from math import pi, sin, tanh
from pathlib import Path
from random import Random
from typing import Any

import mujoco as mj

from ..core import Controller, Vector
from ..inference import digest
from ..simulation import vector
from ._assets import REVISION
from .assets import SOURCES, load_model
from .benchmark import Trial, robot_episode
from .robots import FlightPD, Gait

Score = tuple[bool, float]


class ResidualPolicy:
    """以四个有界特征的加权和修正原始控制器。

    参数和属性 name (机型名) 与 weights (四维元组) 定义策略；base 是经典控制器，
    nq 是位置向量长度。权重只根据训练回报更新，部署时固定。
    """

    def __init__(self, name: str, model: mj.MjModel, weights: Vector) -> None:
        """在 model (MuJoCo 模型) 为 name 机型安装四个 weights 参数，无返回值。"""
        self.name = name
        self.weights = vector(weights, 4)
        self.nq = model.nq
        self.base: Controller
        if name == "cf2":
            self.base = FlightPD(model)
        else:
            self.base = Gait(name, model)

    def reset(self) -> None:
        """重置原始控制器，无参数和返回值。"""
        self.base.reset()

    def _feedback(self, features: Vector) -> float:
        """用 features (四维特征元组) 计算一个介于 −1 与 1 之间的浮点修正量。"""
        return tanh(
            sum(w * tanh(x) for w, x in zip(self.weights, features, strict=True))
        )

    def act(self, observation: Vector, target: Vector) -> Vector:
        """读取 observation (广义状态) 与 target (位置或时间元组)，返回动作元组。"""
        cmd = list(self.base.act(observation, target))
        q = observation[: self.nq]
        v = observation[self.nq :]
        if self.name == "cf2":
            # 机体系俯仰驱动 x，横滚驱动 y，两个方向共用网络并按力矩符号映射。
            for i, axis, sign in ((0, 1, -1), (1, 0, 1)):
                delta = self._feedback(
                    (
                        10 * (target[i] - q[i]),
                        8 * v[i],
                        8 * sign * q[4 + axis],
                        4 * sign * v[3 + axis],
                    )
                )
                cmd[1 + axis] += sign * 0.35 * delta
            return tuple(cmd)

        elapsed = max(0.0, target[0] - 0.35)
        speed = 0.19 if self.name == "go1" else 0.08
        delta = self._feedback(
            (5 * (speed * target[0] - q[0]), 3 * (speed - v[0]), 8 * q[5], v[4])
        )
        delta *= min(1.0, 4 * elapsed)
        if self.name == "go1":
            for leg, sign in enumerate((1, -1, -1, 1)):
                cmd[3 * leg + 1] += 0.04 * delta * sign * sin(elapsed * 2 * pi * 2.3)
        else:
            # 踝关节直接影响双足支撑。把残差限制在 0.004 rad 内。
            cmd[4] += 0.004 * delta
            cmd[10] += 0.004 * delta
        return tuple(cmd)


def search(seed: int, evaluate: Callable[[Vector, int, str], Score]) -> Vector:
    """从 seed (整数) 初始化四个随机权重并返回开发集选中的参数元组。

    evaluate 接收权重元组、轮次与分组名，返回是否未达标和平均误差组成的二元组。
    """
    rng = Random(seed)
    weights = tuple(rng.gauss(0.0, 0.05) for _ in range(4))
    finalists = []
    for iteration, radius in enumerate((0.4, 0.2, 0.1)):
        direction = tuple(rng.gauss(0.0, radius) for _ in weights)
        # 同一外力下比较原参数和两个相反扰动方向，固定每轮三次训练回合。
        candidates = [
            tuple(w + sign * d for w, d in zip(weights, direction, strict=True))
            for sign in (0, 1, -1)
        ]
        weights = min(candidates, key=lambda w: evaluate(w, iteration, "train"))
        finalists.append((evaluate(weights, iteration, "dev"), weights))
    return min(finalists, key=lambda pair: pair[0])[1]


def load_residual(path: Path, model: mj.MjModel, name: str) -> ResidualPolicy:
    """读取 path (JSON 路径) 并按 model 和 name (机型名) 校验，返回残差策略。"""
    data = json.loads(path.read_text(encoding="utf-8"))
    checksum = data.pop("sha256")
    if (
        digest(data) != checksum
        or data["task"] != name
        or data["menagerie"] != REVISION
        or data["format"] != "residual-v1"
    ):
        raise ValueError("残差策略摘要、版本或机型不匹配")
    return ResidualPolicy(name, model, tuple(data["weights"]))


def experiment(directory: Path, out: Path, seed: int) -> list[dict[str, Any]]:
    """在 directory (模型目录) 用整数 seed 训练并复验三个机型。

    out 为新建的输出目录。返回各回合的成绩列表，含训练、开发、保留工况分组。
    """
    models = {name: load_model(name, directory) for name in SOURCES}
    out.mkdir(parents=True, exist_ok=False)
    results = []
    with (out / "episodes.jsonl").open("x", encoding="utf-8") as log:

        def record(row: dict[str, Any]) -> Score:
            """写入 row (逐拍字典)，返回未达标标志和位置均方根误差 (m)。"""
            log.write(json.dumps(row, allow_nan=False) + "\n")
            log.flush()
            results.append(
                {k: v for k, v in row.items() if k not in ("trace", "initial")}
            )
            return not row["success"], row["position_rmse_m"]

        for name, model in models.items():
            _fit(name, model, seed, out, record)

        # 全部机型都已冻结后再测保留工况，不向训练器回传评分。
        for name, model in models.items():
            fitted = load_residual(out / f"{name}.json", model, name)
            for pulse in (0.0, 1.5, -1.5):
                for method, controller in (("baseline", None), ("residual", fitted)):
                    trial = Trial(name, True, 1.0, "holdout", method, pulse)
                    record(robot_episode(model, trial, controller))
    summary = {"seed": seed, "mujoco": mj.__version__, "results": results}
    (out / "summary.json").write_text(
        json.dumps(summary, allow_nan=False, indent=2) + "\n", encoding="utf-8"
    )
    return results


def _fit(
    name: str,
    model: mj.MjModel,
    seed: int,
    out: Path,
    record: Callable[[dict[str, Any]], Score],
) -> None:
    """为 name (机型) 的 model 用整数 seed 搜索参数，向 out 目录写入 JSON。

    record 接收回合记录并返回评分二元组；本函数无返回值。
    """

    def evaluate(weights: Vector, iteration: int, split: str) -> Score:
        """以 weights 元组、iteration 轮次和 split 分组运行回合，返回评分二元组。"""
        pulse = (0.3, -0.6, 0.8)[iteration] if split == "train" else -0.5
        trial = Trial(name, True, 1.0, split, "residual", pulse)
        row = robot_episode(model, trial, ResidualPolicy(name, model, weights))
        return record({**row, "round": iteration + 1, "weights": weights})

    weights = search(seed, evaluate)
    snapshot = {
        "format": "residual-v1",
        "task": name,
        "seed": seed,
        "weights": weights,
        "menagerie": REVISION,
    }
    snapshot["sha256"] = digest(snapshot)
    (out / f"{name}.json").write_text(json.dumps(snapshot) + "\n", encoding="utf-8")


def main() -> None:
    """按命令行指定的模型目录、输出目录及种子运行实验，打印回合数。"""
    parser = argparse.ArgumentParser(description="MuJoCo 四参数反馈残差学习")
    parser.add_argument("--models", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--seed", type=int, default=2026)
    args = parser.parse_args()
    rows = experiment(args.models, args.out, args.seed)
    print(f"共 {len(rows)} 个回合，记录在 {args.out}")


if __name__ == "__main__":
    main()
