"""新息自适应滤波的开发、冻结、独立验证与逐拍复算入口。"""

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
from robot_control_lab.innovation import InnovationConfig, InnovationKalman
from robot_control_lab.kalman_noise import CartNoise, TunedKalman
from robot_control_lab.precision_study import _position
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Simulator

from . import estimation_study as old
from . import kalman_study as fixed
from .estimation_cases import NOISY, Sample, fixed_lqr
from .estimation_score import accuracy, terminal
from .innovation_cases import SPEC, plan, settings
from .innovation_selection import design, improvements, scores, select
from .kalman_stats import summarize
from .servo_score import points
from .servo_study import authorize
from .servo_tune import ROOT

FREEZE = ROOT / "configs/innovation-selected.json"
APPROVAL = ROOT / "configs/innovation-approval.json"
FIXED_HASH = "11c546a92e951d98c937b3fb85f75b1731c42f67c3877924c38f6030e7b13ce7"
Parameters = InnovationConfig | CartNoise


def inputs(policy: MatrixLQR) -> tuple[dict[str, str], CartNoise]:
    """输入原 LQR 8 实例 policy，核对 q22 与原实验依赖，返回摘要表和固定参数。"""
    files = fixed.inputs(policy)
    frozen = json.loads(fixed.FREEZE.read_bytes())
    if (
        fixed._digest(fixed.FREEZE) != FIXED_HASH
        or frozen["sources"] != files
        or frozen["selected"] != "q22"
    ):
        raise ValueError("q22 固定基准或其依赖已改变")
    for path in (
        fixed.FREEZE,
        SPEC,
        Path(__file__),
        ROOT / "harness/innovation_cases.py",
        ROOT / "harness/innovation_selection.py",
        ROOT / "robot_control_lab/innovation.py",
    ):
        files[path.relative_to(ROOT).as_posix()] = fixed._digest(path)
    return files, CartNoise(**frozen["parameters"]["q22"])


def approved(files: dict[str, str], cfg: dict) -> tuple[str, InnovationConfig]:
    """核对源码摘要 files、登记 cfg 与独立预审，返回已审提交和入选配置。"""
    if not APPROVAL.is_file() or not FREEZE.is_file():
        raise ValueError("独立验证需要开发冻结文件与预审记录")
    frozen = json.loads(FREEZE.read_bytes())
    if frozen["id"] != cfg["id"] or frozen["sources"] != files:
        raise ValueError("冻结后的依赖或协议已变化")
    proof = authorize(
        json.loads(APPROVAL.read_bytes()),
        files | {FREEZE.relative_to(ROOT).as_posix(): fixed._digest(FREEZE)},
    )
    entries = design(cfg)
    name = select(frozen["dev"], list(entries))
    if frozen["selected"] != name or frozen["parameters"] != asdict(entries[name]):
        raise ValueError("冻结参数与预先登记的开发选优不一致")
    return proof, entries[name]


class RecordedFilter(InnovationKalman):
    """在 Harness 侧记录每拍的新息和受扰概率，滤波器本身不依赖回放记录。"""

    def reset(self) -> None:
        """无入参。清除上一回合的状态及逐拍记录。"""
        super().reset()
        self.events: list[tuple[float, float]] = []

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入四维测量 measurement 和上拍推力 action（N），返回四维 SI 状态。"""
        value = super().update(measurement, action)
        self.events.append((self.z, self.probability))
        return value


def _loop(
    sample: Sample, policy: MatrixLQR, name: str, observer: RecordedFilter
) -> dict:
    """用已重置的观测器 observer、固定 policy 运行 sample，返回名为 name 的闭环记录。"""
    trial = sample.trial
    sim = Simulator(trial.case, plant=trial.plant, estimator=observer)
    row = study.episode(sim, policy, name, metric=_position)
    row["metrics"].pop("inference_us", None)
    trace = row["trace"]
    # Simulator 在最后一拍后还会采样一次。记录只对准实际参与本拍决策的估计。
    for step, event in zip(trace, observer.events[: len(trace)], strict=True):
        del step["inference_ns"]
        step["projected_z"], step["shock_probability"] = event
    row.update(case_id=sample.key, block=sample.block, group=sample.group)
    row["points"] = points(row)
    row["terminal"] = terminal(row)
    return row


def compare(
    sample: Sample, policy: MatrixLQR, methods: dict[str, Parameters]
) -> tuple[dict, dict]:
    """按工况 sample 让 methods 使用同一固定 policy，返回回放与闭环两份记录。"""
    truth = old.closed_loop(sample, policy, "truth", {})
    tape = old.replay(sample, truth, policy.gain, ["current"])
    closed = {"current": old.closed_loop(sample, policy, "current", {})}
    for name, params in methods.items():
        observer = (
            RecordedFilter(params)
            if isinstance(params, InnovationConfig)
            else TunedKalman(params)
        )
        observations = []
        previous = None
        for measured, action in zip(tape["measurement"], tape["applied"], strict=True):
            observations.append(observer.update(measured, previous))
            previous = action
        tape["estimates"][name] = observations
        tape["errors"][name] = accuracy(tape["state_before"], observations, policy.gain)
        if isinstance(params, InnovationConfig):
            # 为闭环单独创建实例，不带入回放阶段的状态与受扰概率。
            closed[name] = _loop(sample, policy, name, RecordedFilter(params))
        else:
            closed[name] = fixed._controlled(sample, policy, name, params)
    return tape, closed


def detection(trace: list[dict], pulse: bool) -> tuple[int, int]:
    """从闭环轨迹 trace 返回超过 0.5 的次数和可判别拍数，pulse 组按上拍对齐。"""
    values = [
        current["shock_probability"]
        for previous, current in zip(trace[:-1], trace[1:], strict=True)
        if not pulse or previous["pulse"]
    ]
    return sum(p > 0.5 for p in values), len(values)


def _collect(
    folder: Path,
    samples: tuple[Sample, ...],
    policy: MatrixLQR,
    methods: dict[str, Parameters],
    workers: int,
    verify: bool,
) -> tuple[list[dict], dict]:
    """按 samples 顺序将 policy 和 methods 的回合写入目录 folder，返回摘要与检测计数。

    workers 指定进程数，verify 为真时只读复算，所有逐拍输入与闭环输出都必须一致。
    """
    rows = []
    counts = {
        name: {"noise": [0, 0], "pulse": [0, 0]}
        for name, params in methods.items()
        if isinstance(params, InnovationConfig)
    }
    worker = partial(compare, policy=policy, methods=methods)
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
            for name, row in closed.items():
                old._record(streams[1], row, verify)
                trace = row.pop("trace")
                label = "noise" if sample.group in NOISY else sample.group
                if name in counts and label in counts[name]:
                    hits, total = detection(trace, label == "pulse")
                    counts[name][label][0] += hits
                    counts[name][label][1] += total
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
    return rows, counts


def run(
    folder: Path, *, holdout: bool = False, verify: bool = False, workers: int = 1
) -> dict:
    """在新目录 folder 运行开发或 holdout 保留组，返回统计报告。

    verify 指定只读逐拍复算，workers 为进程数。保留组在预审通过前不得生成轨迹。
    """
    if not 1 <= workers <= 6:
        raise ValueError("进程数应在 1 到 6 之间")
    if verify:
        old._document(folder / "checksums.json", old._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)
    cfg = settings()
    policy = fixed_lqr()
    files, q22 = inputs(policy)
    split = "holdout" if holdout else "dev"
    methods: dict[str, Parameters] = {"kf": q22}
    details: dict = {}
    if holdout:
        proof, chosen = approved(files, cfg)
        methods.update(quiet=chosen.quiet(), adaptive=chosen)
        details = {"review": proof, "freeze": fixed._digest(FREEZE)}
    else:
        entries = design(cfg)
        methods.update(entries)
    samples = plan(split)
    names = ["current", *methods]
    manifest = old._manifest(samples, policy, cfg)
    manifest.update(
        sources=files,
        split=split,
        methods=names,
        purpose="comparison" if holdout else "development",
        filters={
            "current": "CartObserver",
            "kf": "q22",
            "first": "首测初值，P0=R",
            "parameters": {key: asdict(p) for key, p in methods.items()},
        },
        **details,
    )
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    old._document(folder / "manifest.json", manifest, verify)
    rows, counts = _collect(folder, samples, policy, methods, workers, verify)
    report = summarize(
        rows, names, cfg["groups"], cfg[split]["pairs"], **cfg["bootstrap"]
    )
    data = scores(report)
    report["detection"] = counts
    if holdout:
        report["relative_to_stronger"] = improvements(data, "adaptive")
    else:
        best = select(data, list(entries))
        report["selection"] = {
            "id": cfg["id"],
            "sources": files,
            "dev": data,
            "selected": best,
            "parameters": asdict(entries[best]),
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
