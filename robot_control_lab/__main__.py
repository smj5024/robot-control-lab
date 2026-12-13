"""一次运行一个教学任务，或执行全部冻结策略的配对实验。"""

import argparse
from pathlib import Path

from .cases import TASKS
from .study import WEIGHTS, evaluate, verify


def main() -> None:
    """解析命令行并打印每种算法的成功数、超时和失败次数。"""
    parser = argparse.ArgumentParser(description="灵伴运动控制实验室")
    commands = parser.add_subparsers(dest="mode", required=True)
    demo = commands.add_parser("demo", help="用两种经典控制器跑开发工况")
    demo.add_argument("--task", choices=TASKS, required=True)
    demo.add_argument("--out", type=Path, required=True)
    compare = commands.add_parser("compare", help="按冻结方案运行正式工况")
    compare.add_argument("--out", type=Path, required=True)
    compare.add_argument("--weights", type=Path, default=WEIGHTS)
    check = commands.add_parser("verify", help="从原始配置逐拍重跑并核对结果")
    check.add_argument("run", type=Path)
    check.add_argument("--weights", type=Path, default=WEIGHTS)
    args = parser.parse_args()
    if args.mode == "verify":
        summary = verify(args.run, args.weights)
    elif args.mode == "demo":
        summary = evaluate(args.out, [args.task])
    else:
        summary = evaluate(args.out, formal=True, folder=args.weights)
    print(f"共 {summary['count']} 回合")
    for row in summary["by_controller"]:
        if row["group"] == "all":
            print(
                (
                    "{task} {controller} 成功 {success}/{n} "
                    "超时 {timeout} 失败 {failure}"
                ).format(**row)
            )


if __name__ == "__main__":
    main()
