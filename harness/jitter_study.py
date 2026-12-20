"""固定 LQR 8 与 a12 的推力修正实验。开发选参，独立预审后运行新保留组。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from dataclasses import asdict
from functools import partial
from pathlib import Path

from robot_control_lab import study
from robot_control_lab.core import Vector
from robot_control_lab.innovation import InnovationConfig
from robot_control_lab.kalman_noise import CartNoise
from robot_control_lab.precision_study import _position
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Simulator
from robot_control_lab.speed_guard import FeedbackEstimate, GuardConfig, SpeedGuard

from . import estimation_study as old
from . import innovation_study as previous
from .estimation_cases import Sample, fixed_lqr
from .estimation_score import terminal
from .jitter_cases import plan, settings
from .jitter_probe import baseline, jitter
from .jitter_selection import design, scores, select
from .jitter_stats import summarize
from .kalman_study import _digest
from .servo_score import points
from .servo_study import authorize
from .servo_tune import ROOT

FREEZE = ROOT / "configs/jitter-selected.json"
APPROVAL = ROOT / "configs/jitter-approval.json"


def inputs(policy: MatrixLQR) -> tuple[dict[str, str], CartNoise, InnovationConfig]:
    """核对冻结的 policy 及两种 KF，返回全部文件摘要、q22 与 a12 配置。"""
    files, q22, a12 = baseline(policy)
    for path in (
        Path(__file__),
        ROOT / "harness/jitter_selection.py",
        ROOT / "harness/jitter_stats.py",
        ROOT / "robot_control_lab/speed_guard.py",
    ):
        files[path.relative_to(ROOT).as_posix()] = _digest(path)
    return files, q22, a12


def approved(files: dict[str, str], cfg: dict) -> tuple[str, GuardConfig, str]:
    """核对实现摘要 files、登记 cfg 和独立预审，返回提交、参数及候选名。"""
    if not APPROVAL.is_file() or not FREEZE.is_file():
        raise ValueError("保留组须先冻结开发参数并通过独立预审")
    frozen = json.loads(FREEZE.read_bytes())
    if frozen["id"] != cfg["id"] or frozen["sources"] != files:
        raise ValueError("登记、依赖或预审对象发生变化")
    proof = authorize(
        json.loads(APPROVAL.read_bytes()),
        files | {FREEZE.relative_to(ROOT).as_posix(): _digest(FREEZE)},
    )
    entries = design()
    name = select(frozen["dev"], list(entries))
    params = {k: asdict(v) for k, v in entries.items()}
    if frozen["selected"] != name or frozen["parameters"] != params:
        raise ValueError("冻结结果与开发选优不一致")
    return proof, entries[name], name


class RecordedGuard(SpeedGuard):
    """仅实验时把控制器的单拍诊断另存为整段 history。"""

    def reset(self) -> None:
        """无入参。清除控制器和当前回合的推力记录。"""
        super().reset()
        self.history: list[tuple[float, float, float]] = []

    def act(self, observation: Vector, target: Vector) -> Vector:
        """按估计 observation 与目标 target 返回推力元组（N）并保留预测。"""
        command = super().act(observation, target)
        self.history.append(self.diagnostic)
        return command


def controlled(
    sample: Sample,
    policy: MatrixLQR,
    cfg: InnovationConfig,
    name: str,
    guard: GuardConfig,
) -> dict:
    """用配置 cfg 的 a12 和 policy 在 sample 上运行 guard，返回名为 name 的记录。"""
    trial = sample.trial
    observer = FeedbackEstimate(cfg)
    control = RecordedGuard(policy, observer, guard)
    sim = Simulator(trial.case, plant=trial.plant, estimator=observer)
    row = study.episode(sim, control, name, metric=_position)
    row["metrics"].pop("inference_us", None)
    for step, event in zip(row["trace"], control.history, strict=True):
        del step["inference_ns"]
        step["raw_lqr_N"], step["correction_N"], step["forecast_m_s"] = event
    row.update(case_id=sample.key, block=sample.block, group=sample.group)
    row["points"] = points(row)
    row["terminal"] = terminal(row)
    return row


def compare(
    sample: Sample,
    policy: MatrixLQR,
    q22: CartNoise,
    a12: InnovationConfig,
    guards: dict[str, GuardConfig],
) -> tuple[dict, dict]:
    """输入 sample、固定 policy、q22、a12 和候选 guards，返回公共回放及各自闭环。"""
    tape, closed = previous.compare(sample, policy, {"kf": q22, "adaptive": a12})
    for name, cfg in guards.items():
        # 推力修正位于估计器下游。同输入回放只算一次，避免把复制结果当成独立证据。
        # force_N 仍表示估计误差引起的原 LQR 力误差，不含后续处理。
        for field in ("errors", "estimates"):
            tape[field][name] = tape[field]["adaptive"]
        closed[name] = controlled(sample, policy, a12, name, cfg)
    for row in closed.values():
        row["jitter"] = jitter(row)
    return tape, closed


def _collect(
    folder: Path,
    samples: tuple[Sample, ...],
    policy: MatrixLQR,
    q22: CartNoise,
    a12: InnovationConfig,
    guards: dict[str, GuardConfig],
    workers: int,
    verify: bool,
) -> list[dict]:
    """按 samples 写入或核对 folder，返回摘要列表。

    policy、q22、a12 和 guards 固定方法，workers 是进程数，verify 为只读复验标志。
    """
    rows = []
    worker = partial(compare, policy=policy, q22=q22, a12=a12, guards=guards)
    with ExitStack() as stack:
        streams = [
            stack.enter_context(
                (folder / f"{key}.jsonl").open(
                    "r" if verify else "x", encoding="utf8", newline="\n"
                )
            )
            for key in ("replay", "episodes")
        ]
        if workers > 1:
            pool = stack.enter_context(ProcessPoolExecutor(workers))
            results = pool.map(worker, samples)
        else:
            results = map(worker, samples)
        for sample, (tape, closed) in zip(samples, results, strict=True):
            old._record(streams[0], tape, verify)
            for row in closed.values():
                old._record(streams[1], row, verify)
                row.pop("trace")
            rows.append(
                {
                    "case_id": sample.key,
                    "group": sample.group,
                    "replay": tape["errors"],
                    "closed": closed,
                }
            )
        if verify and any(f.read(1) for f in streams):
            raise ValueError("存在多余记录")
    return rows


def run(
    folder: Path, *, holdout: bool = False, verify: bool = False, workers: int = 1
) -> dict:
    """输入目录 folder、保留组 holdout、复验 verify 标志和进程数 workers，返回汇总。"""
    if not 1 <= workers <= 6:
        raise ValueError("进程数应在 1 到 6 之间")
    if verify:
        old._document(folder / "checksums.json", old._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)
    cfg = settings()
    policy = fixed_lqr()
    files, q22, a12 = inputs(policy)
    split = "holdout" if holdout else "dev"
    details: dict = {}
    if holdout:
        proof, chosen, name = approved(files, cfg)
        guards = {"guarded": chosen}
        details = {"review": proof, "freeze": _digest(FREEZE), "selected": name}
    else:
        guards = design()
    params = {k: asdict(v) for k, v in guards.items()}
    samples = plan(split)
    names = ["current", "kf", "adaptive", *guards]
    manifest = old._manifest(samples, policy, cfg)
    manifest.update(
        sources=files,
        split=split,
        methods=names,
        purpose="comparison" if holdout else "development",
        filters={"current": "CartObserver", "kf": asdict(q22), "adaptive": asdict(a12)},
        guards=params,
        **details,
    )
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    old._document(folder / "manifest.json", manifest, verify)
    rows = _collect(folder, samples, policy, q22, a12, guards, workers, verify)
    report = summarize(
        rows, names, cfg["groups"], cfg[split]["pairs"], **cfg["bootstrap"]
    )
    if not holdout:
        data = scores(report)
        report["selection"] = {
            "id": cfg["id"],
            "sources": files,
            "dev": data,
            "selected": select(data, list(guards)),
            "parameters": params,
        }
    old._document(folder / "summary.json", report, verify)
    if not verify:
        old._document(folder / "checksums.json", old._hashes(folder), False)
    return report


def main() -> None:
    """无入参。选择一次开发或独立验证，支持只读复算及首次冻结。"""
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    cli.add_argument("--holdout", action="store_true")
    cli.add_argument("--freeze", action="store_true")
    cli.add_argument("--workers", type=int, default=1)
    args = cli.parse_args()
    if args.freeze and (args.holdout or args.verify or FREEZE.exists()):
        cli.error("只允许新开发组首次冻结，不得覆盖")
    report = run(
        args.out or args.verify,
        holdout=args.holdout,
        verify=args.verify is not None,
        workers=args.workers,
    )
    if not args.holdout:
        selected = report["selection"]
        print("开发组入选", selected["selected"])
        if args.freeze:
            with FREEZE.open("x", encoding="utf8", newline="\n") as file:
                json.dump(selected, file, indent=2, ensure_ascii=False, allow_nan=False)
                file.write("\n")
    for name, row in report["all"]["closed"].items():
        hits = report["pulse"]["closed"][name]["metric_counts"]["recovery_s"]
        print(name, "成功", row["success"], "外力恢复", hits)


if __name__ == "__main__":
    main()
