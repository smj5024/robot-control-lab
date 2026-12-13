"""运行可复验的 MuJoCo 迁移、悬停和行走短实验。"""

import argparse
from pathlib import Path

from .assets import fetch
from .benchmark import run


def main() -> None:
    """从命令行读取子命令和路径。下载固定资源，或离线运行并打印回合数。"""
    parser = argparse.ArgumentParser(description="MuJoCo 多形态控制实验")
    commands = parser.add_subparsers(dest="command", required=True)
    download = commands.add_parser("fetch", help="下载约 11 MB 的模型与许可")
    download.add_argument("--models", required=True, type=Path)
    evaluate = commands.add_parser("evaluate", help="离线评测到新目录")
    evaluate.add_argument("--models", required=True, type=Path)
    evaluate.add_argument("--out", required=True, type=Path)
    evaluate.add_argument("--weights", type=Path, help="第一阶段冻结的轮式模型目录")
    args = parser.parse_args()
    if args.command == "fetch":
        fetch(args.models)
        print(f"资源校验完成：{args.models}")
    else:
        summary = run(args.models, args.out, args.weights)
        print(f"共 {len(summary['results'])} 个回合，记录在 {args.out}")


if __name__ == "__main__":
    main()
