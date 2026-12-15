"""在倒立摆开发集比较零步初始网络和训练后网络。"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_control_lab import balance_training as balance  # noqa: E402
from robot_control_lab.inference import (  # noqa: E402
    Dense,
    FrozenPolicy,
    digest,
    policy_from_data,
)


def initial(method: str, seed: int, rate: str) -> FrozenPolicy:
    """用 method、rate (算法与档位名) 和 seed (整数种子) 返回未训练的冻结网络。"""
    env = balance.BalanceEnv()
    model = balance.build(method, env, seed, "lqr", rate)
    data = balance.snapshot(
        model,
        {"task": "cartpole", "method": method, "seed": seed, "rate": rate, "steps": 0},
        env,
    )
    # 训练导出器只接受正步数，初始网络仅在内存中计算，不写入训练快照。
    layers = tuple(
        Dense(tuple(map(tuple, item["weight"])), tuple(item["bias"]))
        for item in data["layers"]
    )
    return FrozenPolicy(
        task="cartpole",
        method=method,
        seed=seed,
        steps=0,
        selected_step=model.num_timesteps,
        sha256=digest(data),
        layout=env.layout,
        layers=layers,
    )


def compare(method: str, seed: int, trained: Path | None) -> dict:
    """输入算法名、整数种子和可选训练目录 trained，返回开发集成功数和平均代价。"""
    rate = "head" if method == "sac" else "medium"
    actor = initial(method, seed, rate)
    count, error = balance.evaluate(actor)
    result = {
        "method": method,
        "seed": seed,
        "rate": rate,
        "initial": {"step": 0, "successes": count, "error": error},
    }
    if trained is not None:
        path = trained / f"cartpole-{method}-{seed}.json"
        data = json.loads(path.read_bytes())
        policy = policy_from_data(data)
        if (
            (policy.task, policy.method, policy.seed) != ("cartpole", method, seed)
            or policy.layout != actor.layout
            or data.get("objective") != balance.VERSION
            or data.get("profile") != "lqr"
            or data.get("rate") != rate
        ):
            raise ValueError(f"{path.name} 不属于本次对照配置")
        count, error = balance.evaluate(policy)
        result["trained"] = {
            "step": policy.selected_step,
            "successes": count,
            "error": error,
        }
    return result


def main() -> None:
    """读取可选命令行参数，向标准输出打印六份开发集结果，不写入文件。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trained", type=Path, help="可选的训练后快照目录")
    args = parser.parse_args()
    balance.torch.set_num_threads(1)
    cases = balance.build_cases("cartpole", "dev")
    comparisons = [
        compare(method, seed, args.trained)
        for method in ("ppo", "sac")
        for seed in (11, 22, 33)
    ]
    report = {"split": "dev", "cases": len(cases), "results": comparisons}
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
