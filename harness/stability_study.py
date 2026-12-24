"""复算倒立摆恢复后的固定窗诊断。只读冻结参数，仅接受新开发工况。"""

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
from .brake_study import APPROVAL, FREEZE
from .jitter_selection import design
from .kalman_study import _digest
from .mpc_trials import baseline
from .servo_tune import ROOT
from .stability_cases import SPEC, plan, quiet, settings
from .stability_stats import Summary
from .stability_trials import METHODS, compare


def inputs() -> tuple[dict, dict]:
    """无入参。返回历史冻结实现及诊断文件摘要和三种方法的参数字典。"""
    if (
        _digest(FREEZE)
        != "3450b58894a8d1dd0fb8b899710d5ce7a91c5eb630aac2c2e8ac542aaacd3af8"
        or _digest(APPROVAL)
        != "23b659e20220280bbbc260cdfa174b9acb6e0c835be2bc0339eb8d845a526d59"
    ):
        raise ValueError("历史选优或预审版本发生变化")
    frozen = json.loads(FREEZE.read_bytes())
    files = frozen["sources"]
    for path, expected in files.items():
        if _digest(ROOT / path) != expected:
            raise ValueError(f"冻结依赖已变更 {path}")
    for source in (
        SPEC,
        FREEZE,
        APPROVAL,
        *[
            ROOT / f"harness/stability_{s}.py"
            for s in ("cases", "trials", "stats", "study")
        ],
    ):
        files[source.relative_to(ROOT).as_posix()] = _digest(source)
    return files, {k: frozen["parameters"][k] for k in METHODS}


def run(folder: Path, *, verify: bool = False, workers: int = 1) -> dict:
    """在目录 folder 用 workers 个进程运行，verify 为真时只读逐拍核对，返回摘要字典。"""
    if not 1 <= workers <= 6:
        raise ValueError("进程数须在 1 到 6 之间")
    if verify:
        old._document(folder / "checksums.json", study._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)
    files, params = inputs()
    cfg = settings()
    samples = plan()
    policy, a12 = baseline()
    manifest = old._manifest(
        tuple(s for p in samples for s in (p, quiet(p))), policy, cfg
    )
    manifest.update(
        sources=files,
        split="dev",
        methods=METHODS,
        filters={"a12": asdict(a12)},
        guard=asdict(design()["g13"]),
        parameters=params,
    )
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    old._document(folder / "manifest.json", manifest, verify)
    summary = Summary()
    work = partial(compare, params=params)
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
        for sample, batch in zip(samples, batches, strict=True):
            if any(r["block"] != sample.block for r in batch):
                raise ValueError("工况顺序错误")
            for row in batch:
                old._record(dest, row, verify)
            summary.add(batch)
        if verify and dest.read(1):
            raise ValueError("逐拍记录有多余回合")
    report = summary.report(cfg)
    old._document(folder / "summary.json", report, verify)
    if not verify:
        old._document(folder / "checksums.json", study._hashes(folder), False)
    return report


def main() -> None:
    """无入参。读取命令行目录和进程数，完成开发复算或生成新记录。"""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    report = run(
        args.verify or args.out, verify=args.verify is not None, workers=args.workers
    )
    print("完成配对工况", report["pairs"]["b12/m33/all"]["n"])


if __name__ == "__main__":
    main()
