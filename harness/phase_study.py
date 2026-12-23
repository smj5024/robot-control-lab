"""固定反馈器的阶段滤波实验。从开发结果中选定一次，再用新开发工况复验。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import partial
from pathlib import Path

from robot_control_lab import study
from robot_control_lab.cart_mpc import MPCConfig
from robot_control_lab.phase_kalman import PhaseConfig

from . import estimation_study as old
from . import stability_study
from .kalman_study import _digest
from .mpc_trials import baseline
from .phase_cases import SPEC, plan, settings
from .phase_stats import rank, summarize
from .phase_trials import compare, metrics
from .servo_tune import ROOT

DESIGN = ROOT / "configs/phase-design.json"
FREEZE = ROOT / "configs/phase-selected.json"


def inputs() -> tuple[dict, dict, MPCConfig]:
    """无入参。核对原冻结依赖和新候选预算，返回摘要、估计器参数和固定 m33。"""
    files, prior = stability_study.inputs()
    for path in (
        SPEC,
        DESIGN,
        Path(__file__),
        ROOT / "configs/fallback-v1.json",
        ROOT / "robot_control_lab/phase_kalman.py",
        ROOT / "harness/phase_cases.py",
        ROOT / "harness/phase_stats.py",
        ROOT / "harness/phase_trials.py",
    ):
        files[path.relative_to(ROOT).as_posix()] = _digest(path)
    rounds = json.loads(DESIGN.read_bytes())
    if not 1 <= len(rounds) <= 3:
        raise ValueError("最多三轮")
    params: dict = {"a12": {}}
    for i, group in enumerate(rounds, 1):
        if not 1 <= len(group) <= 3:
            raise ValueError("每轮最多三项")
        for j, (key, value) in enumerate(group.items(), 1):
            if key != f"k{i}{j}":
                raise ValueError("请按登记顺序排列")
            params[key] = asdict(PhaseConfig(**value))
    return files, params, MPCConfig(**prior["m33"])


def selection(results: dict, files: dict, params: dict) -> dict:
    """从开发摘要 results、版本 files 与参数表 params 返回可审查的选优记录。"""
    order = [k for k in params if k != "a12"]
    ranks = {k: rank(results[k], results["a12"]) for k in order}
    best = max(order, key=ranks.__getitem__)
    if not ranks[best][0]:
        raise ValueError("无可供复验的安全候选")
    return dict(
        id="cart-phase-kf-v1",
        sources=files,
        parameters=params,
        order=order,
        ranks=ranks,
        selected=best,
    )


def locked(files: dict, params: dict) -> dict:
    """核对源码 files、参数 params 与冻结排名，返回原 a12 和选定候选。"""
    info = json.loads(FREEZE.read_bytes())
    order = [k for k in params if k != "a12"]
    if info["id"] != "cart-phase-kf-v1" or set(info["ranks"]) != set(order):
        raise ValueError("冻结批次或排名不完整")
    best = max(order, key=info["ranks"].__getitem__)
    if (
        info["sources"] != files
        or info["parameters"] != params
        or info["order"] != order
        or info["selected"] != best
        or not info["ranks"][best][0]
    ):
        raise ValueError("开发登记或冻结版本不一致")
    return {"a12": {}, best: params[best]}


def run(
    folder: Path,
    *,
    split: str,
    verify: bool,
    workers: int,
    freeze: bool = False,
    trial: int = 0,
) -> dict:
    """在 folder 按 split 和 workers 运行并返回报告。

    verify 只读复算，trial 选开发轮次，freeze 首次记录完整开发的选择。
    """
    if split not in ("dev", "validation") or not 1 <= workers <= 6:
        raise ValueError("仅限开发或复验，进程数 1 到 6")
    if freeze and (verify or split != "dev" or trial or FREEZE.exists()):
        raise ValueError("仅完整开发首次可以定版")
    if verify:
        old._document(folder / "checksums.json", study._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)
    files, params, cfg = inputs()
    if trial:
        if split != "dev" or f"k{trial}1" not in params:
            raise ValueError("无此开发轮次")
        params = {
            k: v for k, v in params.items() if k == "a12" or k.startswith(f"k{trial}")
        }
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
        for sample, batch in zip(
            samples, pool.map(work, samples, chunksize=3), strict=True
        ):
            for k, row in zip(params, batch, strict=True):
                if row["case_id"] != sample.key or row["controller_id"] != k:
                    raise ValueError("工况顺序不符")
                old._record(dest, row, verify)
                rows[k].append(metrics(row))
        if verify and dest.read(1):
            raise ValueError("多余轨迹")
    groups = [s.group for s in samples]
    results = {
        k: summarize(v, rows["a12"], groups, spec[split]) for k, v in rows.items()
    }
    report: dict = {"results": results}
    if split == "dev" and not trial:
        report["selection"] = selection(results, files, params)
    old._document(folder / "summary.json", report, verify)
    if verify and freeze is False and split == "dev" and not trial and FREEZE.is_file():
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
    p.add_argument("--trial", type=int, default=0)
    args = p.parse_args()
    report = run(
        args.out or args.verify,
        split=args.split,
        verify=args.verify is not None,
        workers=args.workers,
        freeze=args.freeze,
        trial=args.trial,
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
