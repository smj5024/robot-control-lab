"""倒立摆独立训练。沿用公共步进、策略导出、断点与开发工况。"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from math import log1p
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np
import torch
from filelock import FileLock
from stable_baselines3 import PPO, SAC
from torch import nn

from controllers.traditional.lqr import LQR
from harness.benchmarks.cartpole import STABLE_LIMITS

from . import training as base
from .cases import build_cases
from .core import Vector
from .inference import FrozenPolicy, digest, policy_from_data
from .simulation import Simulator

PROFILES = ("random", "angle", "lqr")
VERSION = "balance-v1"
RATES = {
    "pilot": (0.0005, 0.0002),
    "small": (0.00008, 0.000001),
    "medium": (0.00015, 0.000003),
    "large": (0.00025, 0.00001),
    "head": (0.00015, 0.00002),
}


def set_actor_rate(model: SAC, rate: float) -> None:
    """对 SAC 模型 model 单独设置策略学习率 rate，保留价值网络学习率。"""

    # SB3 每次梯度更新前重设两个优化器的速率，只在策略一步前调整。
    def before_step(
        optimizer: torch.optim.Optimizer, args: tuple, kwargs: dict
    ) -> None:
        """输入优化器及其位置和关键词参数，更新参数组，无返回值。"""
        for group in optimizer.param_groups:
            group["lr"] = rate

    model.actor.optimizer.register_step_pre_hook(before_step)


def cost(state: Vector) -> float:
    """输入物理状态 (m、m/s、rad、rad/s)，返回四维无量纲偏差。"""
    # 以稳定带为尺度。对数压缩大偏差，保留接近目标时的纠偏信号。
    return (
        sum(
            log1p((x / band) ** 2) for x, band in zip(state, STABLE_LIMITS, strict=True)
        )
        / 4
    )


class BalanceEnv(base.TrainingEnv):
    """倒立摆环境。沿用父类的工况、归一化、观测空间与执行器。"""

    def __init__(self) -> None:
        """固定任务为直立回中，训练和选模使用相互隔离的工况。"""
        super().__init__("cartpole")

    def step(
        self, action: np.ndarray
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        """输入一维归一化推力，返回观测、奖励、越界、截断与附加信息。"""
        obs, _, failed, timeout, info = super().step(action)
        score = cost(self.simulator.state)
        reward = 2.0 - min(6.0, score) - 0.05 * float(action[0]) ** 2
        reward += 4.0 * info["success"] - 25.0 * failed
        return obs, reward, failed, timeout, info


def linear(layer: object) -> nn.Linear:
    """检查给定网络层，返回可读写权重及偏置的全连接层。"""
    if not isinstance(layer, nn.Linear):
        raise TypeError("策略网络结构与已登记的全连接层不符")
    return layer


def actor(model: base.Model) -> tuple[nn.Linear, nn.Linear, nn.Linear]:
    """按 PPO 或 SAC 的结构取两个隐层和动作均值层，返回三元组。"""
    if isinstance(model, PPO):
        net = model.policy.mlp_extractor.policy_net
        return linear(net[0]), linear(net[2]), linear(model.policy.action_net)
    net = model.actor.latent_pi
    return linear(net[0]), linear(net[2]), linear(model.actor.mu)


def symmetry(model: base.Model) -> None:
    """固定 model 动作均值网络的零偏置，保证反向观测产生反向推力。"""
    for layer in actor(model):
        layer.bias.requires_grad_(False)
        layer.bias.zero_()


def initialize(
    model: base.Model, env: BalanceEnv, profile: str, *, r_force: float = 0.1
) -> None:
    """用环境 env 的量程及初值名 profile 初始化 model，r_force 为初始用力权重。"""
    symmetry(model)
    first, middle, last = actor(model)
    # 让直立附近的小信号在各轴上可见。没有改动真实量程和安全边界。
    ranges = torch.tensor([s.high for s in env.layout.states])
    scales = torch.tensor([0.5, 1.0, 0.35, 1.5])
    with torch.no_grad():
        nn.init.orthogonal_(first.weight)
        nn.init.orthogonal_(middle.weight)
        if profile == "random":
            nn.init.orthogonal_(last.weight, gain=0.01)
        else:
            # 只在训练开始前指定零点斜率。之后网络直接输出力，无控制器叠加。
            gains: Vector
            if profile == "angle":
                gains = (0.0, 0.0, 34.0, 8.0)
            elif profile == "lqr":
                gains = tuple(-k for k in LQR(r_force=r_force).gain)
            else:
                raise ValueError("未知的策略初值")
            slope = torch.tensor(gains) * scales / env.layout.actions[0].high
            projection = middle.weight @ first.weight[:, :4]
            last.weight.copy_((projection @ slope).reshape(1, -1))
        first.weight[:, :4].mul_(ranges / scales)
        if isinstance(model, SAC):
            linear(model.actor.log_std).weight.zero_()
            linear(model.actor.log_std).bias.fill_(-2.7)


def build(
    method: str, env: BalanceEnv, seed: int, profile: str, rate: str
) -> base.Model:
    """按算法名、环境、整数种子、初值名和学习率档位构建可训练的 CPU 策略。"""
    network = {"net_arch": [32, 32], "activation_fn": nn.Tanh}
    model: base.Model
    if method == "ppo":
        model = PPO(
            "MlpPolicy",
            env,
            seed=seed,
            device="cpu",
            n_steps=256,
            batch_size=64,
            n_epochs=4,
            learning_rate=RATES[rate][0],
            policy_kwargs={**network, "log_std_init": -2.7},
        )
    elif method == "sac":
        model = SAC(
            "MlpPolicy",
            env,
            seed=seed,
            device="cpu",
            buffer_size=8192,
            batch_size=64,
            learning_starts=128,
            train_freq=4,
            gradient_steps=1,
            learning_rate=0.0002 if rate == "pilot" else 0.001,
            ent_coef=0.025,
            policy_kwargs=network,
        )
    else:
        raise ValueError("请选择 ppo 或 sac")
    initialize(model, env, profile, r_force=0.03 if rate == "head" else 0.1)
    return model


def evaluate(policy: FrozenPolicy) -> tuple[int, float]:
    """用开发集评估冻结策略 policy，返回成功数与四维全程平均代价。"""
    cases = build_cases("cartpole", "dev")
    successes = 0
    total = 0.0
    for case in cases:
        sim = Simulator(case)
        obs, target = sim.reset()
        policy.reset()
        loss = 0.0
        while not sim.done:
            step = sim.step(policy.act(obs, target))
            loss += min(100.0, cost(step.state))
            obs, target = step.observation, step.target
            successes += int(step.success)
        total += (loss + (sim.plant.steps - sim.index) * 100.0) / sim.plant.steps
    return successes, total / len(cases)


def snapshot(model: base.Model, config: dict, env: BalanceEnv) -> dict:
    """按配置 config 和环境 env 导出 model 的参数字典。初值不参与选模。"""
    return {
        **config,
        "layout": asdict(env.layout),
        "selected_step": model.num_timesteps,
        "layers": base._layers(model),
    }


def select(model: base.Model, status: dict, env: BalanceEnv) -> None:
    """比较 model 与已有检查点，只按 env 对应的开发集更新 status。"""
    data = snapshot(model, status["config"], env)
    policy = policy_from_data({**data, "sha256": digest(data)})
    count, loss = evaluate(policy)
    status["history"].append(
        {"step": model.num_timesteps, "successes": count, "error": loss}
    )
    if [count, -loss] > status["score"]:
        status["score"] = [count, -loss]
        status["best"] = data
    print(
        data["method"], data["seed"], data["profile"], status["history"][-1], flush=True
    )


def train(
    method: str,
    seed: int,
    steps: int,
    out: Path,
    profile: str,
    *,
    resume: bool = False,
    rate: str = "medium",
) -> Path:
    """在 out 目录训练指定算法，返回最优开发检查点的 JSON 路径。

    method 和 profile 为算法和初值名，seed 与 steps 为整数种子和步数。
    rate 是学习率档位，resume 为真时，仅从本机同配置的可信断点继续。
    """
    if method not in base.METHODS or profile not in PROFILES or rate not in RATES:
        raise ValueError("算法或初值未登记")
    if type(seed) is not int or not 0 <= seed < 2**32:
        raise ValueError("无效的训练种子")
    if type(steps) is not int or steps <= 0 or steps % 1024:
        raise ValueError("步数须为 1024 的正整数倍")
    out.mkdir(parents=True, exist_ok=True)
    stem = out / f"cartpole-{method}-{seed}"
    torch.set_num_threads(1)
    with FileLock(str(stem.with_suffix(".lock")), timeout=0):
        return run(stem, method, seed, steps, profile, resume, rate)


def run(
    stem: Path,
    method: str,
    seed: int,
    steps: int,
    profile: str,
    resume: bool,
    rate: str,
) -> Path:
    """从路径前缀、算法、种子、预算、初值名、续跑标记与档位执行分段训练，返回路径。"""
    env = BalanceEnv()
    checkpoint = stem.with_suffix(".checkpoint")
    target = stem.with_suffix(".json")
    if (target.exists() or checkpoint.exists()) and not resume:
        raise FileExistsError("请更换输出路径或指定续跑")
    config = {
        "task": "cartpole",
        "method": method,
        "steps": steps,
        "seed": seed,
        "format": "sb3-tanh-v1",
        "objective": VERSION,
        "profile": profile,
        "sb3": base.sb3.__version__,
        "torch": str(torch.__version__),
        "gymnasium": base.gym.__version__,
        "cases_sha256": digest(
            {
                split: [asdict(c) for c in build_cases("cartpole", split)]
                for split in ("train", "dev")
            }
        ),
    }
    if rate != "pilot":
        config["rate"] = rate
    if checkpoint.exists():
        model, status = base._restore(checkpoint, env, config)
        symmetry(model)
    elif target.exists():
        raise ValueError("已有快照但缺少原始断点")
    else:
        model = build(method, env, seed, profile, rate)
        status = {"config": config, "history": [], "score": [], "seconds": 0.0}

    if isinstance(model, SAC) and rate != "pilot":
        set_actor_rate(model, RATES[rate][1])
        if rate == "head":
            # 固定随机特征，只优化动作均值和对数标准差的输出层。
            for layer in actor(model)[:2]:
                layer.weight.requires_grad_(False)
    stride = min(steps // 4, 2048)
    while model.num_timesteps < steps:
        model.set_env(env, force_reset=True)
        wrapper = model.get_env()
        assert wrapper is not None
        start = model.num_timesteps
        segment_seed = (seed + start) % 2**32
        wrapper.seed(segment_seed)
        model.action_space.seed(segment_seed)
        before = perf_counter()
        segment = min(stride, steps - start)
        model.learn(total_timesteps=segment, reset_num_timesteps=False)
        status["seconds"] += perf_counter() - before
        if model.num_timesteps != start + segment:
            raise RuntimeError("实际训练步数不符")
        select(model, status, env)
        base._save(checkpoint, model, status)

    payload = {**status["best"], "history": status["history"]}
    data = {**payload, "sha256": digest(payload), "training_seconds": status["seconds"]}
    if target.exists():
        if data != json.loads(target.read_bytes()):
            raise ValueError("导出文件与断点不一致")
        return target
    temporary = target.with_suffix(".json.tmp")
    temporary.write_bytes((json.dumps(data, allow_nan=False) + "\n").encode("utf8"))
    temporary.replace(target)
    return target


def main() -> None:
    """按命令行参数依次训练种子与算法，输出目录分别保留策略与断点。"""
    parser = argparse.ArgumentParser(description="倒立摆全状态训练")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--profile", choices=PROFILES, default="lqr")
    parser.add_argument("--rate", choices=(*RATES, "auto"), default="auto")
    parser.add_argument("--steps", type=int, default=32768)
    parser.add_argument(
        "--methods", nargs="+", choices=base.METHODS, default=base.METHODS
    )
    parser.add_argument("--seeds", nargs="+", type=int, default=[11, 22, 33])
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    for seed in args.seeds:
        for method in args.methods:
            default = "head" if method == "sac" else "medium"
            rate = default if args.rate == "auto" else args.rate
            train(
                method,
                seed,
                args.steps,
                args.out,
                args.profile,
                resume=args.resume,
                rate=rate,
            )


if __name__ == "__main__":
    main()
