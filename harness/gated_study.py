"""固定反馈器，比较受扰确认与缓退。开发冻结后用全新配对工况复验。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import partial
from pathlib import Path

from robot_control_lab import study
from robot_control_lab.cart_mpc import MPCConfig
from robot_control_lab.gated_kalman import GateConfig

from . import estimation_study as old
from . import phase_study as prior
from .gated_cases import SPEC, plan, settings
from .gated_stats import METHODS, decide, evidence, score
from .gated_stats import report as summarize
from .gated_trials import compare
from .kalman_study import _digest
from .mpc_trials import baseline
from .servo_tune import ROOT

FREEZE = ROOT / "configs/gated-selected.json"
PREVIOUS = "d986223f9e260ec2b286ea50b49dd8517e59894a907d871d9d44117759e96998"


def inputs() -> tuple[dict, dict, MPCConfig]:
    """无入参。校验上一版冻结链，返回源码摘要、四个对照和三个候选及 m33。"""
    files, options, cfg = prior.inputs()
    if _digest(prior.FREEZE) != PREVIOUS:
        raise ValueError("上一版冻结文件已变更")
    controls = prior.locked(files, options)
    for path in (
        SPEC,
        prior.FREEZE,
        Path(__file__),
        ROOT / "robot_control_lab/gated_kalman.py",
        ROOT / "harness/phase_audit.py",
        ROOT / "harness/gated_cases.py",
        ROOT / "harness/gated_stats.py",
        ROOT / "harness/gated_trials.py",
    ):
        files[path.relative_to(ROOT).as_posix()] = _digest(path)
    params = {
        "a12": controls["a12"],
        "k11": options["k11"],
        "force": dict(controls["k31"], quiet=1.0),
        "k31": controls["k31"],
        "hard": asdict(GateConfig(8, 0)),
        "smooth": asdict(GateConfig(8, 6)),
        "unit": asdict(GateConfig(8, 6, 1.0)),
    }
    return files, params, cfg


def selection(data: dict, files: dict, params: dict) -> dict:
    """按开发数值 data 和版本 files、参数 params 生成可复核的唯一选择。"""
    if set(data) != {"a12", *METHODS}:
        raise ValueError("候选不完整")
    return dict(
        id="cart-gated-kf-v1",
        sources=files,
        parameters=params,
        data=data,
        **decide(data),
    )


def locked(files: dict, params: dict) -> dict:
    """按源码 files 和所有配置 params 重算决策，返回两对照与预定复验对象。"""
    info = json.loads(FREEZE.read_bytes())
    if info != selection(info["data"], files, params):
        raise ValueError("版本或选优结论与冻结不一致")
    return {k: params[k] for k in ("a12", "k31", info["selected"])}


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
                rows[k].append(score(row, batch[0]["trace"]))
        if verify and dest.read(1):
            raise ValueError("多余轨迹")
    groups = [s.group for s in samples]
    results = {
        k: summarize(v, rows["a12"], groups, spec[split]) for k, v in rows.items()
    }
    report: dict = {"results": results}
    if split == "dev":
        data = {k: evidence(results[k]) for k in ("a12", *METHODS)}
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
