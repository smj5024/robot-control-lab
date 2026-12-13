"""从命令行按随机种子训练策略，或用冻结模型做对照。"""

from __future__ import annotations

import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .ppo import (
    DEFAULT_TRAINING_SEEDS,
    DEFAULT_WEIGHTS_DIR,
    default_weight_path,
    train_seed_job,
)


def build_parser() -> argparse.ArgumentParser:
    """构建训练和评测命令，返回 argparse.ArgumentParser。"""
    parser = argparse.ArgumentParser(
        prog="python -m controllers.rl",
        description="Train independent reward-driven PPO "
        "cart-pole seeds or run formal evaluation.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    train = sub.add_parser(
        "train", help="train one or more independent RL seeds on CPU"
    )
    seed_group = train.add_mutually_exclusive_group()
    seed_group.add_argument(
        "--seed", type=int, help="train a single training seed (e.g. 11)"
    )
    seed_group.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=None,
        help="train multiple independent seeds (default: 11 22 33)",
    )
    train.add_argument(
        "--out",
        type=Path,
        default=None,
        help="output JSON path (valid only with --seed)",
    )
    train.add_argument(
        "--weights-dir",
        type=Path,
        default=DEFAULT_WEIGHTS_DIR,
        help="directory to write frozen per-seed JSON weight files",
    )
    train.add_argument(
        "--workers",
        type=int,
        default=1,
        help="number of parallel CPU worker processes across seeds (default: 1)",
    )
    train.add_argument(
        "--quiet", action="store_true", help="suppress periodic training logs"
    )

    evaluate = sub.add_parser(
        "evaluate",
        help="run the frozen 24-case formal comparison "
        "via harness.study.run_study and verify it",
    )
    evaluate.add_argument(
        "--out", type=Path, required=True, help="a new run output directory"
    )
    evaluate.add_argument(
        "--weights-dir",
        type=Path,
        default=DEFAULT_WEIGHTS_DIR,
        help="directory containing frozen per-seed weight JSON files",
    )
    evaluate.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=list(DEFAULT_TRAINING_SEEDS),
        help="RL training seeds to evaluate (default: 11 22 33)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """解析 argv (字符串列表或 None)，执行选定任务并返回整数退出码。"""
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "train":
        if args.out is not None and args.seed is None:
            print(
                "RL CLI error: --out can only be used together with --seed",
                file=sys.stderr,
            )
            return 1
        seeds = (
            [args.seed]
            if args.seed is not None
            else (args.seeds or list(DEFAULT_TRAINING_SEEDS))
        )
        jobs = [
            (
                int(seed),
                args.out.resolve()
                if args.out is not None
                else default_weight_path(
                    int(seed), weights_dir=args.weights_dir
                ).resolve(),
                not args.quiet,
            )
            for seed in seeds
        ]
        workers = max(1, min(int(args.workers), len(jobs)))
        if workers == 1:
            results = [train_seed_job(job) for job in jobs]
        else:
            with ProcessPoolExecutor(max_workers=workers) as pool:
                results = list(pool.map(train_seed_job, jobs))
        for seed, digest, succ, total, mean_ret in results:
            print(
                f"Frozen seed={seed}: dev={succ}/{total} mean_return={mean_ret:.2f} "
                f"sha256={digest[:12]}"
            )
        return 0

    from harness.cartpole_comparison import run_cartpole_comparison
    from harness.study import verify

    try:
        summary = run_cartpole_comparison(
            args.out,
            rl_seeds=args.seeds,
            weights_dir=args.weights_dir,
        )
        verify(args.out)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"RL evaluation error: {exc}", file=sys.stderr)
        return 1

    for row in summary["by_controller"]:
        counts = row["status_counts"]
        print(
            f"{row['scenario']} {row['controller_id']}: "
            f"stability={row['stability_rate']:.3f} "
            f"(S={counts['success']} T={counts['timeout']} F={counts['failure']})"
        )
    print(f"Verified formal comparison run: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
