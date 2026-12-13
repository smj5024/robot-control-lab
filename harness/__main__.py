"""在本地运行、复核和汇总评测。"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .cartpole_comparison import run_cartpole_comparison
from .cartpole_lqr import run_cartpole_lqr
from .demo import demo
from .study import verify


def main() -> int:
    """读取命令行参数，运行相应实验或检查记录，返回整数退出码。"""
    parser = argparse.ArgumentParser(description="Robot Control Lab evaluation harness")
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("demo", help="run the deterministic smoke fixture")
    run.add_argument("--out", type=Path, required=True, help="a new run directory")
    cartpole = commands.add_parser(
        "cartpole-lqr", help="run the four upright LQR baseline cases"
    )
    cartpole.add_argument("--out", type=Path, required=True, help="a new run directory")
    pair = commands.add_parser(
        "cartpole-pid-lqr", help="compare cascaded PID and LQR on four identical cases"
    )
    pair.add_argument("--out", type=Path, required=True, help="a new run directory")
    comparison = commands.add_parser(
        "cartpole-comparison",
        help="run the frozen 24-case formal comparison across LQR, PID, and RL seeds",
    )
    comparison.add_argument(
        "--out", type=Path, required=True, help="a new run directory"
    )
    comparison.add_argument(
        "--weights-dir",
        type=Path,
        default=None,
        help="optional directory containing frozen RL weight JSON files",
    )
    comparison.add_argument(
        "--rl-seeds",
        type=int,
        nargs="+",
        default=[11, 22, 33],
        help="RL training seeds to include in the "
        "formal comparison (default: 11 22 33)",
    )
    check = commands.add_parser(
        "verify", help="verify a completed run and recompute its summary"
    )
    check.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "demo":
            demo(args.out)
            print(f"Smoke fixture complete: {args.out}")
        elif args.command in ("cartpole-lqr", "cartpole-pid-lqr"):
            compare_pid = args.command == "cartpole-pid-lqr"
            summary = run_cartpole_lqr(args.out, compare_pid=compare_pid)
            for row in summary["by_controller"]:
                outcome = next(
                    name for name, count in row["status_counts"].items() if count
                )
                label = (
                    f"{row['scenario']} {row['controller_id']}"
                    if compare_pid
                    else row["scenario"]
                )
                print(f"{label}: {outcome}")
            print(f"Cart-pole {'PID/LQR' if compare_pid else 'LQR'} run: {args.out}")
        elif args.command == "cartpole-comparison":
            summary = run_cartpole_comparison(
                args.out,
                rl_seeds=args.rl_seeds,
                weights_dir=args.weights_dir,
            )
            for row in summary["by_controller"]:
                rate = row["stability_rate"]
                counts = row["status_counts"]
                print(
                    f"{row['scenario']} {row['controller_id']}: "
                    f"stability={rate:.3f} (S={counts['success']} "
                    f"T={counts['timeout']} F={counts['failure']})"
                )
            print(f"Cart-pole formal comparison run: {args.out}")
        else:
            verify(args.directory)
            print(f"Verified: {args.directory}")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"Harness error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
