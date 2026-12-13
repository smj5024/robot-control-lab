"""通过公共仿真器训练小型连续动作策略，按开发集选模并导出 JSON。"""

from __future__ import annotations

import argparse
import json
import math
import random
from dataclasses import asdict, dataclass
from io import BytesIO
from pathlib import Path
from time import perf_counter
from typing import Any
from zipfile import ZipFile

import gymnasium as gym
import numpy as np
import stable_baselines3 as sb3
import torch
from filelock import FileLock
from gymnasium.spaces import Box
from stable_baselines3 import PPO, SAC
from torch import nn

from .cases import TASKS, build_cases
from .core import Vector
from .inference import FrozenPolicy, Layout, digest, policy_from_data
from .simulation import Simulator

METHODS = ("ppo", "sac")
ROLLOUT = 128
Model = PPO | SAC


class TrainingEnv(gym.Env[np.ndarray, np.ndarray]):
    """将公共训练工况封装为 Gymnasium 连续动作环境。

    参数和属性 task (str) 指定任务；cases 为训练工况元组，layout 记录信号，
    simulator 是当前回合。观测与动作空间均为归一化的 Box。
    """

    def __init__(self, task: str) -> None:
        """按 task (str，任务名) 创建环境，不访问评测集，无返回值。"""
        self.task = task
        self.cases = build_cases(task, "train")
        self.simulator = Simulator(self.cases[0])
        plant = self.simulator.plant
        self.layout = Layout(plant.states, plant.targets, plant.actions)
        count = len(plant.states) + len(plant.targets)
        self.observation_space = Box(-1.0, 1.0, shape=(count,), dtype=np.float32)
        self.action_space = Box(
            -1.0, 1.0, shape=(len(plant.actions),), dtype=np.float32
        )

    def _encode(self, obs: Vector, target: Vector) -> np.ndarray:
        """把 obs、target (浮点元组) 转成训练用的 float32 一维观测数组。"""
        return np.asarray(self.layout.encode(obs, target), dtype=np.float32)

    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[np.ndarray, dict[str, Any]]:
        """用 seed (可选整数) 抽取训练工况，options (可选字典) 保留给 Gym。

        返回归一化观测数组和工况信息字典。
        """
        super().reset(seed=seed)
        case = self.cases[int(self.np_random.integers(len(self.cases)))]
        self.simulator = Simulator(case)
        return self._encode(*self.simulator.reset()), {"case_seed": case.seed}

    def step(
        self, action: np.ndarray
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        """推进 action (归一化一维数组) 对应的一拍。

        返回下一观测、奖励、物理终止标志、时限标志和附加信息。
        """
        if not self.action_space.contains(action):
            raise ValueError("动作的维度、类型或数值超出训练空间")
        command = self.layout.decode(tuple(map(float, action)))
        result = self.simulator.step(command)
        # 用任务容差统一不同物理量的尺度。越界和时限分别交给 SB3。
        ratio = result.error / self.simulator.plant.tolerance
        reward = (
            0.1
            + 0.6 / (1.0 + ratio**2)
            + 0.3 * math.exp(-0.08 * ratio)
            - 0.02 * float(np.mean(action**2))
            + 2.0 * result.success
            - 10.0 * result.terminated
        )
        return (
            self._encode(result.observation, result.target),
            float(reward),
            result.terminated,
            result.truncated,
            {"error": result.error, "success": result.success},
        )


def _build(method: str, env: TrainingEnv, seed: int) -> Model:
    """用算法 method (str)、训练环境 env 及 seed (int) 创建 CPU 模型。"""
    network = {"net_arch": [32, 32], "activation_fn": nn.Tanh}
    if method == "ppo":
        return PPO(
            "MlpPolicy",
            env,
            seed=seed,
            device="cpu",
            n_steps=ROLLOUT,
            batch_size=64,
            n_epochs=4,
            learning_rate=0.003,
            policy_kwargs={**network, "log_std_init": -1.0},
        )
    if method != "sac":
        raise ValueError("算法应为 ppo 或 sac")
    return SAC(
        "MlpPolicy",
        env,
        seed=seed,
        device="cpu",
        buffer_size=8192,
        batch_size=64,
        learning_starts=64,
        train_freq=4,
        gradient_steps=1,
        learning_rate=0.001,
        policy_kwargs=network,
    )


def _layers(model: Model) -> list[dict[str, Any]]:
    """从 model (PPO 或 SAC) 中提取动作均值网络，返回按层排列的参数列表。"""
    if isinstance(model, PPO):
        hidden = model.policy.mlp_extractor.policy_net
        output = model.policy.action_net
    else:
        hidden = model.actor.latent_pi
        output = model.actor.mu
    return [
        {"weight": layer.weight.detach().tolist(), "bias": layer.bias.detach().tolist()}
        for layer in [*hidden, output]
        if isinstance(layer, nn.Linear)
    ]


def _evaluate(policy: FrozenPolicy) -> tuple[int, float]:
    """在开发集评估 policy (FrozenPolicy)，返回成功数与按时长平均的误差。"""
    cases = build_cases(policy.task, "dev")
    successes = 0
    costs = []
    for case in cases:
        sim = Simulator(case)
        obs, target = sim.reset()
        policy.reset()
        loss = 0.0
        for step in range(sim.plant.steps):
            result = sim.step(policy.act(obs, target))
            loss += min(100.0, result.error / sim.plant.tolerance)
            if result.terminated or result.truncated:
                # 越界余下的每一步均计满额误差，避免提前退出反而得高分。
                loss += 100.0 * (sim.plant.steps - step - 1)
                successes += int(result.success)
                break
            obs, target = result.observation, result.target
        costs.append(loss / sim.plant.steps)
    return successes, sum(costs) / len(costs)


def _random_state() -> dict[str, Any]:
    """无参数，返回 Python、NumPy 和 Torch 的 CPU 随机状态字典。"""
    name, state, pos, cached, value = np.random.get_state()
    return {
        "python": random.getstate(),
        "numpy": [name, np.asarray(state).tolist(), pos, cached, value],
        "torch": torch.get_rng_state().tolist(),
    }


def _restore_random(saved: dict[str, Any]) -> None:
    """从 saved (随机状态字典) 还原训练随机源，无返回值。"""
    version, state, cache = saved["python"]
    random.setstate((version, tuple(state), cache))
    name, keys, pos, cached, value = saved["numpy"]
    np.random.set_state((name, np.asarray(keys, dtype=np.uint32), pos, cached, value))
    torch.set_rng_state(torch.tensor(saved["torch"], dtype=torch.uint8))


def _save(path: Path, model: Model, status: dict[str, Any]) -> None:
    """把 model (PPO/SAC) 及 status (训练进度字典) 原子写入 path (Path)。"""
    temporary = path.with_suffix(".tmp")
    with ZipFile(temporary, "w") as archive:
        model_file = BytesIO()
        model.save(model_file)
        archive.writestr("model.zip", model_file.getvalue())
        if isinstance(model, SAC):
            buffer = BytesIO()
            model.save_replay_buffer(buffer)
            archive.writestr("replay.pkl", buffer.getvalue())
        state = {**status, "rng": _random_state(), "completed": model.num_timesteps}
        archive.writestr("status.json", json.dumps(state, allow_nan=False))
    temporary.replace(path)


def _restore(
    path: Path, env: TrainingEnv, config: dict[str, Any]
) -> tuple[Model, dict[str, Any]]:
    """从本机 path (Path) 恢复训练环境 env 和配置 config (dict) 对应的断点。

    返回模型及进度字典。仅加载本地可信的 SB3 模型及回放池。
    """
    with ZipFile(path) as archive:
        status = json.loads(archive.read("status.json"))
        if status["config"] != config:
            raise ValueError("本次配置与断点不符，请改用新的输出目录")
        model_type = PPO if config["method"] == "ppo" else SAC
        model = model_type.load(
            BytesIO(archive.read("model.zip")), env=env, device="cpu"
        )
        if isinstance(model, SAC):
            model.load_replay_buffer(BytesIO(archive.read("replay.pkl")))
    if model.num_timesteps != status["completed"]:
        raise ValueError("模型步数与断点进度不符")
    _restore_random(status.pop("rng"))
    return model, status


def _select(model: Model, status: dict[str, Any], layout: Layout) -> None:
    """用开发集筛选 model (PPO/SAC)，就地更新 status (字典)，layout 为通道表。

    无返回值。候选只比较成功数和归一化误差。
    """
    config = status["config"]
    candidate = {
        **config,
        "layout": asdict(layout),
        "selected_step": model.num_timesteps,
        "layers": _layers(model),
    }
    policy = policy_from_data({**candidate, "sha256": digest(candidate)})
    successes, error = _evaluate(policy)
    score = [successes, -error]
    status["history"].append(
        {"step": model.num_timesteps, "successes": successes, "error": error}
    )
    if score > status["score"]:
        status["best"] = candidate
        status["score"] = score


def train(
    task: str, method: str, seed: int, steps: int, out: Path, *, resume: bool = False
) -> Path:
    """在 CPU 训练一个策略，返回冻结 JSON 路径 Path。

    参数 task、method (str) 为任务和算法名，seed、steps (int) 为种子和总步数。
    out (Path) 为本机目录；resume (bool) 表示允许从相同配置的断点续跑。
    """
    if task not in TASKS or method not in METHODS:
        raise ValueError("未知任务或算法")
    if not 0 <= seed < 2**32 or steps < ROLLOUT or steps % ROLLOUT:
        raise ValueError("种子应为 uint32，训练步数必须是 128 的正整数倍")

    out.mkdir(parents=True, exist_ok=True)
    stem = f"{task}-{method}-{seed}"
    with FileLock(str(out / f"{stem}.lock"), timeout=0):
        return _run_training(task, method, seed, steps, out / stem, resume)


def _run_training(
    task: str, method: str, seed: int, steps: int, stem: Path, resume: bool
) -> Path:
    """在独占的 stem (文件名前缀路径) 记录训练结果，返回策略 JSON 路径。

    task、method 指定任务和算法，seed、steps 为整数种子和步数，resume 决定续跑。
    """
    checkpoint = stem.with_suffix(".checkpoint")
    target = stem.with_suffix(".json")
    if not resume and (checkpoint.exists() or target.exists()):
        raise FileExistsError(f"{stem} 已有记录，请指定新目录或使用 --resume")
    if target.exists() and not checkpoint.exists():
        raise ValueError("缺少本机断点，请使用新目录")

    env = TrainingEnv(task)
    config = {
        "format": "sb3-tanh-v1",
        "task": task,
        "method": method,
        "seed": seed,
        "steps": steps,
        "sb3": sb3.__version__,
        "torch": str(torch.__version__),
        "gymnasium": gym.__version__,
        "cases_sha256": digest(
            {k: [asdict(c) for c in build_cases(task, k)] for k in ("train", "dev")}
        ),
    }
    torch.set_num_threads(1)
    if checkpoint.exists():
        model, status = _restore(checkpoint, env, config)
    else:
        model = _build(method, env, seed)
        status = {"config": config, "history": [], "score": [], "seconds": 0.0}

    # 划分至多四段，每段从可重现的新回合开始，续跑也执行相同步骤。
    segment = ROLLOUT * math.ceil(steps / (4 * ROLLOUT))
    while model.num_timesteps < steps:
        model.set_env(env, force_reset=True)
        wrapped = model.get_env()
        assert wrapped is not None
        start = model.num_timesteps
        segment_seed = (seed + start) % 2**32
        wrapped.seed(segment_seed)
        model.action_space.seed(segment_seed)
        count = min(segment, steps - start)
        clock = perf_counter()
        model.learn(total_timesteps=count, reset_num_timesteps=False)
        status["seconds"] += perf_counter() - clock
        if model.num_timesteps != start + count:
            raise RuntimeError("采样步数与预算不符")
        _select(model, status, env.layout)
        _save(checkpoint, model, status)

    payload = {**status["best"], "history": status["history"]}
    data = {
        **payload,
        "sha256": digest(payload),
        "training_seconds": status["seconds"],
    }
    if target.exists():
        if json.loads(target.read_text(encoding="utf-8")) != data:
            raise FileExistsError("已发布的策略与断点不符，请选择新目录")
        return target
    staging = target.with_suffix(".json.tmp")
    staging.write_text(json.dumps(data, allow_nan=False) + "\n", encoding="utf-8")
    staging.replace(target)
    return target


@dataclass(frozen=True)
class SB3Trainer:
    """组装一个可恢复训练任务。参数及属性 task、method 为任务名、算法名字符串，
    seed 为非负整数随机种子。
    """

    task: str
    method: str
    seed: int

    def train(self, output: Path, steps: int, resume: bool = False) -> Path:
        """向 output (目录路径) 写入 steps (整数) 步训练成果，返回策略路径。

        resume (布尔值) 开启后从本机上一次成功保存的段落继续。
        """
        return train(self.task, self.method, self.seed, steps, output, resume=resume)


def main() -> None:
    """按命令行任务、算法、种子依次训练，打印每个快照的路径和用时，无返回值。"""
    parser = argparse.ArgumentParser(description="通用连续动作策略训练")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--tasks", nargs="+", choices=TASKS, default=TASKS)
    parser.add_argument("--methods", nargs="+", choices=METHODS, default=METHODS)
    parser.add_argument("--seeds", nargs="+", type=int, default=[11, 22, 33])
    parser.add_argument("--steps", type=int, default=32768)
    parser.add_argument("--resume", action="store_true", help="从本机可信断点继续")
    args = parser.parse_args()
    for task in args.tasks:
        for method in args.methods:
            for seed in args.seeds:
                start = perf_counter()
                job = SB3Trainer(task, method, seed)
                path = job.train(args.out, args.steps, resume=args.resume)
                print(f"{path.name} {perf_counter() - start:.2f} s", flush=True)


if __name__ == "__main__":
    main()
