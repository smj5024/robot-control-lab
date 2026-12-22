"""倒立摆 MPC 实验入口。开发选参，冻结后复验，独立预审后才运行正式组。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from dataclasses import asdict
from functools import partial
from pathlib import Path

from robot_control_lab import study

from . import estimation_study as old
from . import jitter_study as previous
from .estimation_cases import fixed_lqr
from .kalman_study import _digest
from .mpc_cases import SPEC, plan, settings
from .mpc_stats import issues, select, summarize
from .mpc_trials import compare
from .servo_study import authorize
from .servo_tune import ROOT

FREEZE = ROOT / "configs/mpc-selected.json"
APPROVAL = ROOT / "configs/mpc-approval.json"


def _sources(files: dict[str, str]) -> dict[str, str]:
    """在原输入摘要 files 上增加 MPC 实现、协议参数与基准，返回新字典。"""
    paths = (
        SPEC,
        previous.FREEZE,
        previous.APPROVAL,
        Path(__file__),
        ROOT / "robot_control_lab/cart_mpc.py",
        ROOT / "harness/mpc_cases.py",
        ROOT / "harness/mpc_trials.py",
        ROOT / "harness/mpc_stats.py",
    )
    return files | {p.relative_to(ROOT).as_posix(): _digest(p) for p in paths}


def frozen(files: dict[str, str], params: dict, formal: bool) -> tuple[str, str]:
    """校验源码 files、候选 params 和正式标志 formal，返回选中编号及预审提交。"""
    data = json.loads(FREEZE.read_bytes())
    if (
        data["id"] != "cart-mpc-v1"
        or data["sources"] != files
        or data["parameters"] != params
        or data["order"] != list(params)
        or set(data["dev"]) != set(params)
    ):
        raise ValueError("冻结开发版本与当前实现不符")
    dev = {name: data["dev"][name] for name in params}
    name = select(dev)
    if data["selected"] != name or (name is None and formal):
        raise ValueError("没有符合全部条件的冻结候选")
    # 未达标仅允许额外开发诊断预先指定的 m21，不得进入正式组。
    if name is None:
        if "m21" not in dev:
            raise ValueError("未登记开发诊断对照")
        name = "m21"
    proof = ""
    if formal:
        if not APPROVAL.is_file():
            raise ValueError("正式组须先经独立预审")
        proof = authorize(
            json.loads(APPROVAL.read_bytes()),
            files | {FREEZE.relative_to(ROOT).as_posix(): _digest(FREEZE)},
        )
    return name, proof


def run(
    folder: Path,
    *,
    split: str = "dev",
    verify: bool = False,
    workers: int = 1,
) -> dict:
    """按 split 和进程数 workers 在 folder 运行或只读复算（verify），返回比较报告。"""
    if split not in ("dev", "replica", "holdout") or not 1 <= workers <= 6:
        raise ValueError("批次名无效或进程数不在 1 到 6")
    if verify:
        old._document(folder / "checksums.json", study._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)
    cfg = settings()
    policy = fixed_lqr()
    files, _, a12 = previous.inputs(policy)
    _, guard, tag = previous.approved(files, previous.settings())
    if tag != "g13":
        raise ValueError("主对照必须为冻结 g13")
    files = _sources(files)
    params: dict[str, dict] = {"a12": {}, "g13": {}}
    for batch in cfg["rounds"]:
        params.update(batch)
    proof = ""
    if split != "dev":
        name, proof = frozen(files, params, split == "holdout")
        params = {k: params[k] for k in ("a12", "g13", name)}
    samples = plan(split)
    manifest = old._manifest(samples, policy, cfg)
    manifest.update(
        sources=files,
        split=split,
        review=proof,
        methods=list(params),
        parameters=params,
        filters={"a12": asdict(a12)},
        guard=asdict(guard),
        freeze=_digest(FREEZE) if split != "dev" else None,
    )
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    old._document(folder / "manifest.json", manifest, verify)
    data: dict[str, list[dict]] = {k: [] for k in params}
    work = partial(compare, params=params, guard=guard)
    with ExitStack() as stack:
        dest = stack.enter_context(
            (folder / "episodes.jsonl").open(
                "r" if verify else "x", encoding="utf8", newline="\n"
            )
        )
        if workers > 1:
            pool = stack.enter_context(ProcessPoolExecutor(workers))
            batches = pool.map(work, samples, chunksize=2)
        else:
            batches = map(work, samples)
        for batch in batches:
            for row in batch:
                old._record(dest, row, verify)
                row.pop("trace")
                data[row["controller_id"]].append(row)
        if verify and dest.read(1):
            raise ValueError("逐拍记录中存在多余回合")
    results = summarize(data, samples, cfg[split])
    report: dict = {
        "results": results,
        "issues": {
            k: issues(v, results["g13"])
            for k, v in results.items()
            if k.startswith("m")
        },
    }
    if split == "dev":
        # 只冻结选优所需摘要，逐拍记录和详细指标留在本机。
        report["selection"] = {
            "id": cfg["id"],
            "sources": files,
            "parameters": params,
            "order": list(params),
            "dev": {
                k: {
                    "all": v["all"],
                    "groups": {"clean": {"success": v["groups"]["clean"]["success"]}},
                }
                for k, v in results.items()
            },
            "selected": select(results),
        }
    old._document(folder / "summary.json", report, verify)
    if not verify:
        old._document(folder / "checksums.json", study._hashes(folder), False)
    return report


def main() -> None:
    """无入参。按命令行执行指定批次，开发首次可冻结合格方案，不覆盖已有文件。"""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    parser.add_argument("--split", choices=["dev", "replica", "holdout"], default="dev")
    parser.add_argument("--workers", default=1, type=int)
    parser.add_argument("--freeze", action="store_true")
    args = parser.parse_args()
    if args.freeze and (args.verify or args.split != "dev" or FREEZE.exists()):
        parser.error("只可首次开发时冻结")
    report = run(
        args.out or args.verify,
        split=args.split,
        workers=args.workers,
        verify=args.verify is not None,
    )
    for name, values in report["results"].items():
        row = values["all"]
        print(
            name,
            "成功、车位和车速超限、恢复、抖动",
            *(row[k] for k in ("success", "x_over", "v_over", "recovered", "du_N")),
            "未达标",
            report["issues"].get(name, []),
        )
    if args.freeze:
        selected = report["selection"]
        if selected["selected"] is None:
            print("无合格方案，保留原配置。仅登记开发诊断用的 m21。")
        with FREEZE.open("x", encoding="utf8", newline="\n") as dest:
            json.dump(selected, dest, ensure_ascii=False, allow_nan=False, indent=2)
            dest.write("\n")
        print("开发已冻结", selected["selected"])


if __name__ == "__main__":
    main()
