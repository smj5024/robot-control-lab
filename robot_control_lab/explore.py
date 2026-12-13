"""单轮电机 PI + 残差 PPO 搜索。训练条件可变，开发评分与留出规则固定。"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from math import isclose, sqrt
from pathlib import Path
from statistics import fmean
from typing import Any

from .cases import Scenario, build_cases
from .controls import ResidualController
from .core import Controller, Vector
from .inference import Layout, digest, policy_from_data
from .models import defaults, make_controller
from .models.motor import VOLTAGE, Motor
from .tuning import _measure, _reject, _save

Report = dict[str, Any]
Cases = tuple[Scenario, ...]
STEPS = 512
SEED = 4101
SCALE = 0.15


@dataclass(frozen=True)
class Candidate:
    """参数与属性 name 是方案名，penalty 是电压惩罚系数，width 是每层神经元数。"""

    name: str
    penalty: float
    width: int


PLAN = (
    Candidate("residual", 0.02, 32),
    Candidate("reward", 0.005, 32),
    Candidate("width", 0.02, 16),
)


def _groups() -> tuple[Cases, Cases, Cases]:
    """返回训练、选参和留出复验三组独立的电机工况元组。"""
    train = build_cases("motor", "train")
    dev = build_cases("motor", "dev")
    pick = tuple(c for c in dev if c.variant < 4)
    check = tuple(c for c in dev if c.variant >= 4)
    if (
        (len(train), len(pick), len(check)) != (24, 16, 8)
        or any(c.split != "train" for c in train)
        or any(c.split != "dev" for c in dev)
        or any(c.task != "motor" for c in train + dev)
        or len({c.seed for c in train + dev}) != 48
    ):
        raise ValueError("训练与开发工况分组无效")
    return train, pick, check


def _protocol(train: Cases, pick: Cases, check: Cases) -> Report:
    """输入训练、选参和复验工况元组，返回运行前固定的实验配置字典。"""
    groups = {"train": train, "selection": pick, "confirmation": check}
    return {
        "version": "motor-residual-v1",
        "base_pi": defaults("motor", "pi"),
        "algorithm": "pi+ppo",
        "scale": SCALE,
        "seed": SEED,
        "budget": {"rounds": 1, "candidates": 3, "per_candidate": STEPS},
        "plan": [asdict(c) for c in PLAN],
        "seeds": {k: [c.seed for c in v] for k, v in groups.items()},
        "cases_sha256": digest({k: [asdict(c) for c in v] for k, v in groups.items()}),
    }


def _train(spec: Candidate, row: Report) -> Report:
    """根据 spec 训练，逐拍累计 row 字典的采样量，返回独立的 PPO 残差快照。"""
    import numpy as np
    import stable_baselines3 as sb3
    import torch

    from .training import ROLLOUT, TrainingEnv, _layers

    class ResidualEnv(TrainingEnv):
        """电机残差环境。pi 为基线控制器，inputs 保存当拍可见的观测与参考。"""

        def __init__(self) -> None:
            """初始化电机训练环境和独立 PI，无返回值。"""
            super().__init__("motor")
            self.pi = make_controller("motor", "pi")

        def _encode(self, obs: Vector, target: Vector) -> np.ndarray:
            """保存 obs、target 物理量元组，返回父类归一化的浮点数组。"""
            self.inputs = obs, target
            return super()._encode(obs, target)

        def reset(
            self, *, seed: int | None = None, options: Report | None = None
        ) -> tuple[np.ndarray, Report]:
            """清除积分，传入可选整数种子和选项字典，返回首拍观测与工况字典。"""
            self.pi.reset()
            return super().reset(seed=seed, options=options)

        def step(
            self, action: np.ndarray
        ) -> tuple[np.ndarray, float, bool, bool, Report]:
            """传入单元素归一化残差数组，返回观测、奖励、终止、截断和信息字典。"""
            if row["spent"] >= STEPS or not self.action_space.contains(action):
                raise ValueError("训练超出预算或动作非法")
            # PI 与补偿电压先相加再限幅，供父类按总电压计算动作惩罚。
            voltage = self.pi.act(*self.inputs)[0]
            total = np.clip(voltage / VOLTAGE + SCALE * action, -1.0, 1.0)
            row["spent"] += 1
            obs, reward, terminal, timeout, info = super().step(total)
            reward += (0.02 - spec.penalty) * float(np.mean(total**2))
            return obs, reward, terminal, timeout, info

    torch.set_num_threads(1)
    env = ResidualEnv()
    if env.cases != _groups()[0]:
        raise ValueError("采样器偏离登记的训练工况")
    model = sb3.PPO(
        "MlpPolicy",
        env,
        device="cpu",
        seed=SEED,
        n_steps=ROLLOUT,
        batch_size=64,
        n_epochs=4,
        learning_rate=0.003,
        policy_kwargs={
            "net_arch": [spec.width, spec.width],
            "activation_fn": torch.nn.Tanh,
            "log_std_init": -1.0,
        },
    )
    model.learn(total_timesteps=STEPS)
    if model.num_timesteps != STEPS or row["spent"] != STEPS:
        raise RuntimeError("训练步数与预算不一致")
    payload = {
        "format": "sb3-tanh-v1",
        "task": "motor",
        "method": "ppo",
        "seed": SEED,
        "steps": STEPS,
        "selected_step": STEPS,
        "recipe": asdict(spec),
        "sb3": sb3.__version__,
        "torch": str(torch.__version__),
        "layout": asdict(env.layout),
        "layers": _layers(model),
    }
    return {**payload, "sha256": digest(payload)}


def _controller(row: Report | None) -> Controller:
    """将候选记录字典 row 恢复为组合控制器，None 表示只用 PI。"""
    pi = make_controller("motor", "pi")
    if row is None:
        return pi
    policy = policy_from_data(row["policy"])
    spec = PLAN[row["index"]]
    if (
        row["policy"]["recipe"] != asdict(spec)
        or (policy.task, policy.method, policy.seed) != ("motor", "ppo", SEED)
        or (policy.steps, policy.selected_step) != (STEPS, STEPS)
        or policy.layout != Layout(Motor.states, Motor.targets, Motor.actions)
        or any(len(layer.bias) != spec.width for layer in policy.layers[:-1])
    ):
        raise ValueError("候选快照与预登记方案不一致")
    return ResidualController(pi, policy, SCALE)


def _score(cases: Cases, row: Report | None) -> Report:
    """在开发工况元组 cases 执行候选字典 row 或原版 PI，返回误差和失败记录。"""
    policy = _controller(row)
    runs = [_measure(case, policy) for case in cases]
    return {
        "rmse": sqrt(fmean(r["error_sq"] for r in runs)),
        "success": sum(r["ok"] for r in runs),
        "out_of_bounds": [r["seed"] for r in runs if r["failed"]],
        "timeout": [r["seed"] for r in runs if not r["ok"] and not r["failed"]],
    }


def _pick(data: Report) -> int | None:
    """从记录字典 data 的合格方案中按误差选最优序号，均被拒绝则返回 None。"""
    base = data["baseline"]
    eligible = []
    for row in data["attempts"]:
        if "failure" in row and (not row["failure"] or "metrics" in row):
            raise ValueError("失败记录不一致")
        if "failure" not in row:
            metrics = row["metrics"]
            if not _reject("track", base, base, metrics):
                eligible.append((metrics["rmse"], row["index"]))
    return min(eligible)[1] if eligible else None


def _confirm(data: Report, cases: Cases) -> Report:
    """仅用复验工况元组 cases 检查记录 data 中已冻结的赢家，返回复验字典。"""
    base = _score(cases, None)
    selected = data["frozen"]
    result: Report = {"baseline": base, "accepted": None}
    if selected is None:
        result["reason"] = "选参阶段无合格候选"
        return result
    trial = _score(cases, data["attempts"][selected])
    result["candidate"] = trial
    result["reason"] = _reject("track", base, base, trial)
    if not result["reason"]:
        result["accepted"] = selected
    return result


def _read(path: Path, status: str) -> Report:
    """读取 path 指定的文件，校验摘要、协议和状态 status，返回去掉摘要的字典。"""
    data = json.loads(path.read_text(encoding="utf-8"))
    if (
        not isinstance(data, dict)
        or data.pop("sha256", None) != digest(data)
        or data.get("status") != status
        or data.get("protocol") != _protocol(*_groups())
    ):
        raise ValueError("实验记录校验失败、协议变更或实验尚未完成")
    return data


def explore(output: Path) -> Report:
    """用固定预算训练三组候选，写入新文件 output (Path)，返回含复验的实验字典。"""
    train, pick, check = _groups()
    data: Report = {
        "status": "running",
        "protocol": _protocol(train, pick, check),
        "baseline": _score(pick, None),
        "attempts": [],
        "spent": 0,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.touch(exist_ok=False)
    _save(output, data)
    for i, spec in enumerate(PLAN):
        row: Report = {"index": i, "spent": 0}
        data["attempts"].append(row)
        try:
            row["policy"] = _train(spec, row)
            row["metrics"] = _score(pick, row)
            row["reason"] = _reject(
                "track", data["baseline"], data["baseline"], row["metrics"]
            )
        except (ValueError, ArithmeticError, RuntimeError, AssertionError) as exc:
            row["failure"] = f"{type(exc).__name__}: {exc}"
        finally:
            data["spent"] += row["spent"]
            _save(output, data)
    data["frozen"] = _pick(data)
    data["status"] = "frozen"
    _save(output, data)
    # 复验使用落盘后的快照，不继承训练实例、积分状态或训练环境的随机源。
    data = _read(output, "frozen")
    data["confirmation"] = _confirm(data, check)
    data["status"] = "complete"
    _save(output, data)
    return data


def _matches(saved: Report, actual: Report) -> bool:
    """比较保存和复算的指标字典，返回 bool，仅容许 RMSE 的浮点求和尾差。"""
    if saved.keys() != actual.keys():
        return False
    for name, value in actual.items():
        if name == "rmse":
            if not isclose(saved[name], value, rel_tol=1e-10, abs_tol=1e-12):
                return False
        elif isinstance(value, dict):
            if not _matches(saved[name], value):
                return False
        elif saved[name] != value:
            return False
    return True


def verify(path: Path) -> Report:
    """从 path (Path) 重新执行开发集和冻结复验，无需训练依赖，返回核对后的记录。"""
    data = _read(path, "complete")
    _, pick, check = _groups()
    attempts = data["attempts"]
    if (
        len(attempts) != len(PLAN)
        or data["spent"] != sum(row["spent"] for row in attempts)
        or not _matches(data["baseline"], _score(pick, None))
    ):
        raise ValueError("候选数、预算或基线不一致")
    for index, row in enumerate(attempts):
        if row["index"] != index or not 0 <= row["spent"] <= STEPS:
            raise ValueError("候选编号或采样量不符")
        if "failure" in row and (not row["failure"] or "metrics" in row):
            raise ValueError("失败记录不一致")
        if "failure" not in row:
            metrics = _score(pick, row)
            reason = _reject("track", data["baseline"], data["baseline"], metrics)
            if (
                row["spent"] != STEPS
                or not _matches(row["metrics"], metrics)
                or reason != row["reason"]
            ):
                raise ValueError("选参复算不一致")
    if data["frozen"] != _pick(data) or not _matches(
        data["confirmation"], _confirm(data, check)
    ):
        raise ValueError("冻结或复验结果不一致")
    return data


def load_controller(path: Path, *, original: bool = False) -> Controller:
    """复核实验文件 path (Path)，返回入选控制器，original 为真时返回原始 PI。"""
    data = verify(path)
    index = data["confirmation"]["accepted"]
    return _controller(None if original or index is None else data["attempts"][index])


def main() -> None:
    """从命令行启动单轮搜索或无训练复算，打印预算与复验结果，无返回值。"""
    cli = argparse.ArgumentParser(description=__doc__)
    group = cli.add_mutually_exclusive_group(required=True)
    group.add_argument("--out", type=Path)
    group.add_argument("--verify", type=Path)
    args = cli.parse_args()
    data = verify(args.verify) if args.verify else explore(args.out)
    print(
        json.dumps(
            {k: data[k] for k in ("spent", "frozen", "confirmation")},
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    main()
