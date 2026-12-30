"""渐进制动回中 MPC 实验入口。开发选参，冻结后复验，独立预审后才运行正式组。"""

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
from .brake_cases import SPEC, plan, settings
from .brake_stats import issues, select, summarize
from .brake_trials import BASES, compare, references
from .kalman_study import _digest
from .mpc_trials import baseline
from .servo_study import authorize
from .servo_tune import ROOT

FREEZE = ROOT / "configs/brake-selected.json"
APPROVAL = ROOT / "configs/brake-approval.json"


def _sources(files: dict[str, str]) -> dict[str, str]:
    """在原输入摘要 files 上增加渐进制动控制实现、协议参数与基准，返回新字典。"""
    paths = (
        SPEC,
        Path(__file__),
        ROOT / "robot_control_lab/brake_mpc.py",
        ROOT / "harness/brake_cases.py",
        ROOT / "harness/brake_trials.py",
        ROOT / "harness/brake_stats.py",
    )
    return files | {p.relative_to(ROOT).as_posix(): _digest(p) for p in paths}


def frozen(files: dict[str, str], params: dict, formal: bool) -> tuple[str, str]:
    """校验源码 files、候选 params 和正式标志 formal，返回选中编号及预审提交。"""
    data = json.loads(FREEZE.read_bytes())
    if (
        data["id"] != "cart-brake-v1"
        or data["sources"] != files
        or data["parameters"] != params
        or data["order"] != list(params)
        or set(data["dev"]) != set(params)
    ):
        raise ValueError("冻结开发版本与当前实现不符")
    dev = {name: data["dev"][name] for name in params}
    name = select(dev)
    if data["selected"] != name:
        raise ValueError("冻结研究对象与开发选优不一致")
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
    policy, a12 = baseline()
    files, guard, params = references()
    files = _sources(files)
    for batch in cfg["rounds"]:
        params.update(batch)
    proof = ""
    if split != "dev":
        name, proof = frozen(files, params, split == "holdout")
        params = {k: params[k] for k in (*BASES, name)}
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
            k: {b: issues(v, results[b]) for b in BASES}
            for k, v in results.items()
            if k not in BASES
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
                    "hold": v["hold"],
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
    """无入参。按命令行执行指定批次，开发首次可冻结研究对象，不覆盖已有文件。"""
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
            "成功、车位和车速超限、恢复、抖动、持续",
            *(row[k] for k in ("success", "x_over", "v_over", "recovered", "du_N")),
            values["hold"]["sustained"],
            "未达标",
            report["issues"].get(name, []),
        )
    if args.freeze:
        selected = report["selection"]
        with FREEZE.open("x", encoding="utf8", newline="\n") as dest:
            json.dump(selected, dest, ensure_ascii=False, allow_nan=False, indent=2)
            dest.write("\n")
        print("冻结研究对象，保留原基准", selected["selected"])


if __name__ == "__main__":
    main()
