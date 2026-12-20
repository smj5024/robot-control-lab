"""倒立摆线性 KF 固定协方差整定、预审后的独立评测与逐拍复核。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from functools import partial
from hashlib import sha256
from pathlib import Path
from typing import TextIO

from robot_control_lab import study
from robot_control_lab.kalman_noise import CartNoise, TunedKalman
from robot_control_lab.precision_study import _position
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Simulator

from . import estimation_study as old
from .estimation_cases import SPEC as ORIGINAL
from .estimation_cases import Sample, fixed_lqr
from .estimation_score import accuracy, terminal
from .kalman_cases import APPROVAL, FREEZE, SPEC, plan, settings
from .kalman_design import BASES, design, model, select
from .kalman_stats import summarize
from .servo_score import points
from .servo_study import authorize
from .servo_tune import DEV, ROOT


def _digest(path: Path) -> str:
    """对文本文件 path 按统一 LF 换行返回 SHA-256 摘要字符串。"""
    return sha256(path.read_text(encoding="utf8").encode()).hexdigest()


def inputs(policy: MatrixLQR) -> dict[str, str]:
    """按冻结控制器 policy 返回原实验和本次额外设计、评分与仿真依赖的摘要。"""
    paths = [
        SPEC,
        ORIGINAL,
        DEV,
        Path(__file__),
        ROOT / "robot_control_lab/kalman_noise.py",
        ROOT / "harness/kalman_cases.py",
        ROOT / "harness/kalman_design.py",
        ROOT / "harness/kalman_stats.py",
        ROOT / "harness/servo_study.py",
    ]
    files = old._manifest((), policy, {})["sources"]
    return files | {p.relative_to(ROOT).as_posix(): _digest(p) for p in paths}


def _approved(files: dict[str, str]) -> tuple[str, dict]:
    """核对 inputs 摘要 files、冻结文件与预审提交，返回提交和唯一获选参数字典。"""
    if not FREEZE.is_file() or not APPROVAL.is_file():
        raise ValueError("独立验证需要冻结设计和预审记录")
    frozen = json.loads(FREEZE.read_bytes())
    if frozen["sources"] != files or frozen["id"] != settings()["id"]:
        raise ValueError("冻结后依赖变化，请重新复验")
    audit = json.loads(APPROVAL.read_bytes())
    proof = authorize(
        audit, files | {FREEZE.relative_to(ROOT).as_posix(): _digest(FREEZE)}
    )
    key = frozen["selected"]
    valid = [k for k, v in frozen["criteria"].items() if not v["excluded"]]
    if key != min(valid, key=lambda k: frozen["criteria"][k]["loss"]):
        raise ValueError("获选参数不符合开发组排序")
    # 仅在原 KF 自身获选时，复用原参数作为零变化对照。
    params = CartNoise() if key == "kf" else CartNoise(**frozen["parameters"][key])
    return proof, {"tuned": params}


def _controlled(sample: Sample, policy: MatrixLQR, name: str, noise: CartNoise) -> dict:
    """用 sample 工况、固定 policy、名称 name 和协方差 noise 返回完整闭环记录。"""
    trial = sample.trial
    sim = Simulator(trial.case, plant=trial.plant, estimator=TunedKalman(noise))
    row = study.episode(sim, policy, name, metric=_position)
    row["metrics"].pop("inference_us", None)
    for step in row["trace"]:
        del step["inference_ns"]
    row.update(case_id=sample.key, block=sample.block, group=sample.group)
    row["points"] = points(row)
    row["terminal"] = terminal(row)
    return row


def compare(
    sample: Sample, policy: MatrixLQR, candidates: dict[str, CartNoise]
) -> tuple[dict, dict]:
    """用 sample 和固定 policy 对照 candidates，返回同输入回放与独立闭环字典。"""
    truth = old.closed_loop(sample, policy, "truth", {})
    tape = old.replay(sample, truth, policy.gain, list(BASES))
    closed = {name: old.closed_loop(sample, policy, name, {}) for name in BASES}
    for name, noise in candidates.items():
        # 观测在施力前。只告知滤波器上一拍电机限幅后的力，外力不可见。
        observer = TunedKalman(noise)
        observations = []
        previous = None
        measurements = zip(tape["measurement"], tape["applied"], strict=True)
        for measured, action in measurements:
            observations.append(observer.update(measured, previous))
            previous = action
        tape["estimates"][name] = observations
        tape["errors"][name] = accuracy(tape["state_before"], observations, policy.gain)
        closed[name] = _controlled(sample, policy, name, noise)
    return tape, closed


def _collect(
    folder: Path,
    samples: tuple[Sample, ...],
    policy: MatrixLQR,
    candidates: dict[str, CartNoise],
    workers: int,
    verify: bool,
) -> list[dict]:
    """将 samples 按原顺序写入 folder，返回去除轨迹的回合摘要列表。

    policy 为固定 LQR，candidates 为名称到参数的字典，workers 为进程数。
    verify 为真时仅检查原始记录。进程数不影响种子、方法顺序和浮点计算顺序。
    """
    briefs = []
    with ExitStack() as stack:
        files: dict[str, TextIO] = {}
        for key in ("replay", "episodes"):
            path = folder / (key + ".jsonl")
            files[key] = stack.enter_context(
                path.open("r" if verify else "x", encoding="utf8", newline="\n")
            )
        worker = partial(compare, policy=policy, candidates=candidates)
        if workers > 1:
            pool = stack.enter_context(ProcessPoolExecutor(workers))
            results = pool.map(worker, samples)
        else:
            results = map(worker, samples)
        for sample, (tape, closed) in zip(samples, results, strict=True):
            old._record(files["replay"], tape, verify)
            for row in closed.values():
                old._record(files["episodes"], row, verify)
                del row["trace"]
            briefs.append(
                {
                    "case_id": sample.key,
                    "group": sample.group,
                    "replay": tape["errors"],
                    "closed": closed,
                }
            )
        if verify and any(f.read(1) for f in files.values()):
            raise ValueError("存在多余的回合")
    return briefs


def run(
    folder: Path, *, holdout: bool = False, verify: bool = False, workers: int = 1
) -> dict:
    """在新目录 folder 运行整定，holdout 指定保留组，verify 指定只读复算。

    workers 为并行进程数，返回各组汇总。保留组禁止生成或重选候选。
    """
    if not 1 <= workers <= 6:
        raise ValueError("进程数应在 1 到 6 之间")
    cfg = settings()
    policy = fixed_lqr()
    files = inputs(policy)
    split = "holdout" if holdout else "dev"
    if verify:
        old._document(folder / "checksums.json", old._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)

    if holdout:
        proof, candidates = _approved(files)
        details: dict = {"review": proof, "freeze": _digest(FREEZE)}
    else:
        proposed = design(policy)
        candidates = {k: CartNoise(**v["noise"]) for k, v in proposed.items()}
        details = {"designs": proposed}
    samples = plan(split)
    names = [*BASES, *candidates]
    manifest = old._manifest(samples, policy, cfg)
    b = model().B
    tuned = {}
    for name, candidate in candidates.items():
        q, r = candidate.matrices(b)
        tuned[name] = {"process": q.tolist(), "measurement": r.tolist()}
    manifest["filters"].pop("lowpass")
    manifest.update(
        sources=files,
        split=split,
        methods=names,
        candidates=tuned,
        purpose="comparison" if holdout else "development",
        **details,
    )
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    old._document(folder / "manifest.json", manifest, verify)
    briefs = _collect(folder, samples, policy, candidates, workers, verify)
    report = summarize(
        briefs, names, cfg["groups"], cfg[split]["pairs"], **cfg["bootstrap"]
    )
    if not holdout:
        report["selection"] = {
            "id": cfg["id"],
            "sources": files,
            "parameters": {k: v["noise"] for k, v in proposed.items()},
            **select(report, list(candidates)),
        }
    old._document(folder / "summary.json", report, verify)
    if not verify:
        old._document(folder / "checksums.json", old._hashes(folder), False)
    return report


def main() -> None:
    """无入参。解析输出目录、预审、并行和冻结选项，在终端打印配对结果。"""
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="本机新目录")
    mode.add_argument("--verify", type=Path, help="只读复算已有目录")
    cli.add_argument("--holdout", action="store_true", help="只比较预审后的冻结方案")
    cli.add_argument("--workers", type=int, default=1)
    cli.add_argument("--freeze", action="store_true", help="首次保存最小选优配置")
    args = cli.parse_args()
    if args.freeze and (args.holdout or args.verify or FREEZE.exists()):
        cli.error("只允许新开发组首次冻结，不能覆盖已选配置")
    result = run(
        args.out or args.verify,
        holdout=args.holdout,
        verify=args.verify is not None,
        workers=args.workers,
    )
    if not args.holdout:
        selection = result["selection"]
        print("开发组入选", selection["selected"])
        if args.freeze:
            with FREEZE.open("x", encoding="utf8", newline="\n") as file:
                json.dump(
                    selection, file, ensure_ascii=False, indent=2, allow_nan=False
                )
                file.write("\n")
    for name, row in result["all"]["closed"].items():
        pulse = result["pulse"]["closed"][name]
        print(
            name,
            "总通过",
            row["success"],
            "纯噪声通过",
            result["noise"]["closed"][name]["success"],
            "外力恢复",
            pulse["metric_counts"]["recovery_s"],
        )


if __name__ == "__main__":
    main()
