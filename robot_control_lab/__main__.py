"""一次运行一个教学任务，或执行全部冻结策略的配对实验。"""

import argparse
import json
from pathlib import Path

from . import balance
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
    compare.add_argument("--task", choices=TASKS)
    compare.add_argument("--legacy", action="store_true", help="复现 v2.2 原版")
    compare.add_argument("--holdout", action="store_true", help="新旧倒立摆配对验证")
    compare.add_argument("--weights", type=Path, help="v2.2 权重目录")
    compare.add_argument("--balance-weights", type=Path, help="新版倒立摆权重目录")
    check = commands.add_parser("verify", help="从原始配置逐拍重跑并核对结果")
    check.add_argument("run", type=Path)
    check.add_argument("--weights", type=Path)
    check.add_argument("--balance-weights", type=Path)
    args = parser.parse_args()
    if args.mode == "verify":
        protocol = json.loads((args.run / "manifest.json").read_bytes())["protocol"]
        if protocol == balance.PROTOCOL:
            if args.weights:
                parser.error("新版复验请使用 --balance-weights")
            summary = balance.verify(args.run, args.balance_weights or balance.WEIGHTS)
        elif protocol == "lab-v2.2":
            if args.balance_weights:
                parser.error("旧版复验请使用 --weights")
            summary = verify(args.run, args.weights or WEIGHTS)
        else:
            parser.error("未知的实验版本")
    elif args.mode == "demo":
        summary = evaluate(args.out, [args.task])
    elif args.legacy or args.weights:
        if args.holdout or args.balance_weights:
            parser.error("旧版参数不支持新版倒立摆或保留组")
        tasks = (args.task,) if args.task else TASKS
        summary = evaluate(args.out, tasks, formal=True, folder=args.weights or WEIGHTS)
    else:
        if args.holdout and args.task not in (None, "cartpole"):
            parser.error("保留组只支持倒立摆")
        tasks = (args.task or "cartpole",) if args.task or args.holdout else TASKS
        summary = balance.evaluate(
            args.out,
            tasks,
            holdout=args.holdout,
            folder=args.balance_weights or balance.WEIGHTS,
        )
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
