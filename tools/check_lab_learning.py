"""复核教学页的训练曲线。需要 train 依赖，默认在 CPU 内存中复跑六份策略。

在项目根目录执行 python -B tools/check_lab_learning.py。
快速检查可加 --seed 22 --checkpoints 3。每段先平均训练损失，再对种子取均值。
成功数和开发代价用同组 24 个工况核验，与优化器的损失分开计算。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from statistics import fmean
from typing import Any

import gymnasium
import stable_baselines3
import torch
from stable_baselines3.common.logger import Logger

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_control_lab import balance  # noqa: E402
from robot_control_lab import balance_training as train
from robot_control_lab.inference import digest, policy_from_data  # noqa: E402
from robot_control_lab.study import SEEDS  # noqa: E402

LOSS_KEYS = {
    "ppo": ("train/policy_gradient_loss", "train/value_loss"),
    "sac": ("train/actor_loss", "train/critic_loss"),
}


class LossLog(Logger):
    """记录指定算法的两项损失。samples 按指标暂存当前一段的数值列表。"""

    def __init__(self, method: str) -> None:
        """按算法名 method（ppo 或 sac）创建只在内存记录的日志。"""
        super().__init__(folder=None, output_formats=[])
        self.samples: dict[str, list[float]] = {key: [] for key in LOSS_KEYS[method]}

    def record(
        self, key: str, value: Any, exclude: str | tuple[str, ...] | None = None
    ) -> None:
        """按字符串 key 保存标量 value，exclude 为 SB3 可选的输出格式名或元组。"""
        if key in self.samples:
            self.samples[key].append(float(value))
        super().record(key, value, exclude)

    def take(self) -> dict[str, float]:
        """返回本段各项训练损失均值并清空样本。缺失指标时停止复核。"""
        means = {key: fmean(values) for key, values in self.samples.items()}
        for values in self.samples.values():
            values.clear()
        return means


def registered(method: str, seed: int) -> dict:
    """按算法名 method 和整数种子 seed 核验权重与环境，返回配置和历史字典。"""
    # 复用正式入口对训练工况、筛选规则、格式、摘要及网络结构的检查。
    balance.load_balance(method, seed)
    path = balance.WEIGHTS / f"cartpole-{method}-{seed}.json"
    data = json.loads(path.read_bytes())
    versions = {
        "torch": str(torch.__version__),
        "sb3": stable_baselines3.__version__,
        "gymnasium": gymnasium.__version__,
    }
    for key, actual in versions.items():
        if data[key] != actual:
            raise ValueError(f"{key} 需要 {data[key]}，当前为 {actual}")
    return data


def replay(method: str, seed: int, count: int) -> list[dict]:
    """复跑算法 method、整数种子 seed 的前 count 个检查点，返回各段记录列表。"""
    data = registered(method, seed)
    exported = {
        "layout",
        "selected_step",
        "layers",
        "sha256",
        "training_seconds",
        "history",
    }
    config = {k: v for k, v in data.items() if k not in exported}
    env = train.BalanceEnv()
    try:
        model = train.build(method, env, seed, data["profile"], data["rate"])
        if isinstance(model, train.SAC):
            # 与 balance_training.run 的 head 方案相同，只更新策略输出层和价值网络。
            train.set_actor_rate(model, train.RATES["head"][1])
            for layer in train.actor(model)[:2]:
                layer.weight.requires_grad_(False)
        log = LossLog(method)
        model.set_logger(log)
        rows = []
        for point in data["history"][:count]:
            # 分段重置环境和动作采样种子，训练进度与优化器跨段保留。
            model.set_env(env, force_reset=True)
            segment_seed = (seed + model.num_timesteps) % 2**32
            wrapper = model.get_env()
            if wrapper is None:
                raise RuntimeError("未初始化训练环境")
            wrapper.seed(segment_seed)
            model.action_space.seed(segment_seed)
            step = point["step"]
            model.learn(
                total_timesteps=step - model.num_timesteps, reset_num_timesteps=False
            )
            snapshot = train.snapshot(model, config, env)
            label = f"{method} 种子 {seed} 第 {step} 步"
            if model.num_timesteps != step:
                raise ValueError(f"{label} 步数不符")
            selected = step == data["selected_step"]
            if selected and snapshot["layers"] != data["layers"]:
                raise ValueError(f"{label} 入选网络权重不符")
            policy = policy_from_data({**snapshot, "sha256": digest(snapshot)})
            if train.evaluate(policy) != (point["successes"], point["error"]):
                raise ValueError(f"{label} 开发成功数或四维代价不符")
            rows.append({**point, "selected": selected, **log.take()})
        return rows
    finally:
        env.close()


def curves(method: str, seeds: tuple[int, ...], count: int) -> dict:
    """输入算法名、整数种子元组和检查点数，返回成功数、损失曲线及已核验的入选步数。"""
    runs = [replay(method, seed, count) for seed in seeds]
    points = list(zip(*runs, strict=True))
    return {
        "steps": [row["step"] for row in runs[0]],
        "checked_selected_steps": {
            seed: row["step"]
            for seed, run in zip(seeds, runs, strict=True)
            for row in run
            if row["selected"]
        },
        "successes": [sum(row["successes"] for row in group) for group in points],
        "mean_training_losses": {
            key: [fmean(row[key] for row in group) for group in points]
            for key in LOSS_KEYS[method]
        },
    }


def main() -> None:
    """解析可选算法、种子和检查点数量。仅完整通过核对后向标准输出打印 JSON。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--method", choices=LOSS_KEYS, help="只复跑一种算法")
    parser.add_argument("--seed", type=int, choices=SEEDS, help="只检查一个训练种子")
    parser.add_argument("--checkpoints", type=int, choices=range(1, 17), default=16)
    args = parser.parse_args()
    torch.set_num_threads(1)
    methods = [args.method] if args.method else list(LOSS_KEYS)
    seeds = (args.seed,) if args.seed is not None else SEEDS
    cases = train.build_cases("cartpole", "dev")
    output = {
        "seeds": seeds,
        "dev_episodes_per_point": len(cases) * len(seeds),
        "curves": {k: curves(k, seeds, args.checkpoints) for k in methods},
    }
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
