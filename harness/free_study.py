"""固定 a12，对照三条基线、单独解除偏差限制和独立全时域 MPC。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import partial
from pathlib import Path

from robot_control_lab import study
from robot_control_lab.cart_mpc import MPCConfig
from robot_control_lab.free_mpc import LinearConfig

from . import estimation_study as old
from . import gated_study as prior
from .free_cases import SPEC, plan, settings
from .free_stats import choose, evidence, issues, measure, summarize
from .free_trials import compare
from .jitter_selection import design
from .kalman_study import _digest
from .mpc_trials import baseline
from .phase_stats import summarize as paired
from .servo_tune import ROOT

FREEZE = ROOT / "configs/free-selected.json"
PREVIOUS = "03abadb8d4aa195c3f6c55e352e396d4b422564f74b79a1b8b2d1e7a03bff60f"
BASES = ("m33", "lqr", "g13", "released")


def inputs() -> tuple[dict, dict, MPCConfig]:
    """无入参。校验上一版冻结链，返回源码摘要、对照及候选及 m33。"""
    files, options, cfg = prior.inputs()
    if _digest(prior.FREEZE) != PREVIOUS:
        raise ValueError("上一版冻结文件已变更")
    prior.locked(files, options)
    for path in (
        SPEC,
        prior.FREEZE,
        Path(__file__),
        ROOT / "robot_control_lab/free_mpc.py",
        ROOT / "harness/free_cases.py",
        ROOT / "harness/free_stats.py",
        ROOT / "harness/free_trials.py",
        ROOT / "harness/jitter_selection.py",
    ):
        files[path.relative_to(ROOT).as_posix()] = _digest(path)
    params: dict = {
        "m33": asdict(cfg),
        "lqr": {},
        "g13": asdict(design()["g13"]),
        "released": dict(asdict(cfg), margin=0.0),
    }
    # 首轮含解除限制，另两轮各三个，按预登记顺序一次配对跑完。
    groups = settings()["rounds"]
    if [len(g) for g in groups] != [2, 3, 3]:
        raise ValueError("每轮最多三项，首轮含解除限制")
    for i, group in enumerate(groups, 1):
        for j, values in enumerate(group, 1):
            params[f"h{i}{j}"] = asdict(LinearConfig(*values))
    return files, params, cfg


def selection(data: dict, files: dict, params: dict) -> dict:
    """按开发数值 data 和版本 files、参数 params 生成可复核的唯一选择。"""
    order = [k for k in params if k not in BASES]
    return dict(
        id="cart-free-mpc-v1",
        sources=files,
        parameters=params,
        data=data,
        order=order,
        **choose(data, order),
    )


def locked(files: dict, params: dict) -> dict:
    """按源码 files 和所有配置 params 重算决策，返回四条固定方法与复验对象。"""
    info = json.loads(FREEZE.read_bytes())
    if info != selection(info["data"], files, params):
        raise ValueError("版本或选优结论与冻结不一致")
    return {k: params[k] for k in (*BASES, info["selected"])}


def run(
    folder: Path,
    *,
    split: str,
    verify: bool,
    workers: int,
    freeze: bool = False,
    audit: bool = False,
) -> dict:
    """在 folder 按 split 和 workers 运行并返回报告。

    verify 逐拍复算，audit 仅读取轨迹重算评分，freeze 首次记录开发选择。
    """
    if split not in ("dev", "validation") or not 1 <= workers <= 6:
        raise ValueError("仅限开发或复验，进程数 1 到 6")
    if audit and not verify:
        raise ValueError("轨迹审计必须只读")
    if freeze and (verify or split != "dev" or FREEZE.exists()):
        raise ValueError("仅完整开发首次可以定版")
    if verify:
        old._document(folder / "checksums.json", study._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)
    files, params, cfg = inputs()
    if split == "validation":
        params = locked(files, params)
        files[FREEZE.relative_to(ROOT).as_posix()] = _digest(FREEZE)
    samples = plan(split)
    policy, a12 = baseline()
    spec = settings()
    manifest = old._manifest(samples, policy, spec)
    manifest.update(
        sources=files,
        split=split,
        methods=list(params),
        m33=asdict(cfg),
        filters={"a12": asdict(a12)},
        parameters=params,
    )
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    old._document(folder / "manifest.json", manifest, verify)
    rows: dict[str, list[dict]] = {k: [] for k in params}
    with (
        ProcessPoolExecutor(workers) as pool,
        (folder / "episodes.jsonl").open(
            "r" if verify else "x", encoding="utf8", newline="\n"
        ) as dest,
    ):
        work = partial(compare, params=params, cfg=cfg)
        batches = None if audit else pool.map(work, samples, chunksize=3)
        for sample in samples:
            batch = (
                [json.loads(dest.readline()) for _ in params]
                if batches is None
                else next(batches)
            )
            for k, row in zip(params, batch, strict=True):
                if (
                    row["case_id"] != sample.key
                    or row["controller_id"] != k
                    or row["group"] != sample.group
                    or row["block"] != sample.block
                ):
                    raise ValueError("工况顺序不符")
                if not audit:
                    old._record(dest, row, verify)
                rows[k].append(measure(row, batch[0]["trace"]))
        if verify and dest.read(1):
            raise ValueError("多余轨迹")
    groups = [s.group for s in samples]
    results = {
        k: summarize(v, rows["m33"], groups, spec[split]) for k, v in rows.items()
    }
    report: dict = {"results": results}
    report["issues"] = {
        k: issues(evidence(v), evidence(results["m33"]))
        for k, v in results.items()
        if k != "m33"
    }
    if split == "validation":
        # 对 m33 的区间在 results 中，另外两基线和单项对照保留同样的配对差。
        best = next(k for k in params if k not in BASES)
        report["secondary"] = {
            k: paired(rows[best], rows[k], groups, spec[split])["effects"]
            for k in BASES[1:]
            if results[k]["effects"] and results[best]["effects"]
        }
    if split == "dev":
        data = {k: evidence(results[k]) for k in params if k not in BASES[1:]}
        report["selection"] = selection(data, files, params)
    old._document(folder / "summary.json", report, verify)
    if verify and split == "dev" and FREEZE.is_file():
        if study.encode(report["selection"]) != study.encode(
            json.loads(FREEZE.read_bytes())
        ):
            raise ValueError("开发复算与冻结记录不符")
    if not verify:
        old._document(folder / "checksums.json", study._hashes(folder), False)
    if freeze:
        with FREEZE.open("x", encoding="utf8", newline="\n") as f:
            f.write(
                json.dumps(report["selection"], ensure_ascii=False, indent=2) + "\n"
            )
    return report


def main() -> None:
    """无入参。读取开发批次，打印成功、恢复、持续和力差等配对结果。"""
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    p.add_argument("--split", default="dev", choices=("dev", "validation"))
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--freeze", action="store_true")
    mode.add_argument("--audit", type=Path)
    args = p.parse_args()
    report = run(
        args.out or args.verify or args.audit,
        split=args.split,
        verify=args.out is None,
        workers=args.workers,
        freeze=args.freeze,
        audit=args.audit is not None,
    )
    for k, v in report["results"].items():
        a, b = v["all"], v["groups"]["pulse"]
        print(
            k,
            *[a[m] for m in ("success", "position", "speed")],
            *[b[m] for m in ("recovered", "sustained", "hold8", "hold15", "hold45")],
            *[round(a[m], 7) for m in ("jitter", "theta_rmse", "omega_rmse")],
        )


if __name__ == "__main__":
    main()
