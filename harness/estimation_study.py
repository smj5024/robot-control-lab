"""固定 LQR 8 的倒立摆状态估计实验。先回放同一段输入，再逐个闭环。"""

from __future__ import annotations

import argparse
import platform
from contextlib import ExitStack
from dataclasses import asdict, replace
from hashlib import sha256
from pathlib import Path
from typing import TextIO

import numpy as np
import scipy

from robot_control_lab import cart_filters, study
from robot_control_lab.core import Vector
from robot_control_lab.precision_study import _position
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Sensor, Simulator, vector
from robot_control_lab.study import encode

from .benchmarks.cartpole import CONTROL_HZ, DURATION_S, STABLE_LIMITS
from .estimation_cases import NOISY, NoiseProbe, Sample, fixed_lqr, plan, registration
from .estimation_score import HOLD, accuracy, summarize, terminal
from .servo_score import points
from .servo_tune import ROOT, sources


def _manifest(samples: tuple[Sample, ...], policy: MatrixLQR, spec: dict) -> dict:
    """按样本 samples、冻结控制器 policy、登记 spec 记录输入、实现与运行环境。"""
    files = sources()
    for path in (
        "harness/estimation_cases.py",
        "harness/estimation_score.py",
        "harness/estimation_study.py",
        "robot_control_lab/cart_filters.py",
        "robot_control_lab/controls.py",
        "robot_control_lab/core.py",
    ):
        files[path] = sha256(
            (ROOT / path).read_text(encoding="utf8").encode()
        ).hexdigest()
    q, r = cart_filters.noise_covariances()
    return {
        "registration": spec,
        "sources": files,
        "runtime": {
            "python": platform.python_version(),
            "numpy": np.__version__,
            "scipy": scipy.__version__,
        },
        "lqr": {"q": policy.q_diag, "r": policy.r_force, "K": policy.gain},
        "filters": {
            "lowpass": cart_filters.LOWPASS_ALPHA,
            "process": q.tolist(),
            "measurement": r.tolist(),
            "first": "首测为初值，递推滤波后验初始协方差为测量协方差",
        },
        "hz": CONTROL_HZ,
        "steps": DURATION_S * CONTROL_HZ,
        "limits": STABLE_LIMITS,
        "last_steps": HOLD,
        "cases": [asdict(sample) for sample in samples],
    }


def estimate(
    name: str, measurements: list[Vector], actions: list[Vector]
) -> list[Vector]:
    """输入方法名、四维测量序列及同拍实加力序列，逐拍返回施力前估计。

    测量采用 SI 单位，力为单元素元组（N）。本拍动作要到下一拍才能进入估计器。
    """
    estimator = cart_filters.build_estimator(name)
    if estimator is not None:
        estimator.reset()
    previous = None
    result = []
    for measured, action in zip(measurements, actions, strict=True):
        obs = measured if estimator is None else estimator.update(measured, previous)
        result.append(vector(obs, 4))
        previous = action
    return result


def replay(sample: Sample, reference: dict, gain: Vector, names: list[str]) -> dict:
    """按工况 sample 给真值参照 reference 重采样，返回各方法的估计与误差。

    gain 为原 LQR 四维增益，names 为方法名列表。真值不作为任何估计器的输入。
    """
    trace = reference["trace"]
    if len(trace) != CONTROL_HZ * DURATION_S or reference["status"] == "failure":
        raise ValueError("真值参考轨迹中断，不能生成等长回放")
    # trace[k] 记录施力后的状态，必须向前错开一拍，首拍使用初值。
    states = [reference["initial_state"], *(step["state_after"] for step in trace[:-1])]
    sensor = Sensor(sample.trial.plant.states, sample.trial.case)
    measurements = [sensor.read(state) for state in states]
    actions = [step["applied"] for step in trace]
    estimates = {
        name: states if name == "truth" else estimate(name, measurements, actions)
        for name in names
    }
    return {
        "case_id": sample.key,
        "state_before": states,
        "measurement": measurements,
        "applied": actions,
        "estimates": estimates,
        "errors": {name: accuracy(states, estimates[name], gain) for name in names},
    }


def closed_loop(sample: Sample, policy: MatrixLQR, name: str, masks: dict) -> dict:
    """用同一 policy 对工况 sample 闭环，按 name 和诊断通道表 masks 选择传感链。"""
    trial = sample.trial
    sim: Simulator
    if name == "truth":
        # 理想传感器仅用于仿真参照，外力与参数偏差仍然存在。
        sim = Simulator(replace(trial.case, noise=0.0), plant=trial.plant)
    elif name.startswith("mute_"):
        if sample.group not in NOISY:
            raise ValueError("逐通道诊断仅针对三档纯噪声")
        sim = NoiseProbe(trial, tuple(masks[name.removeprefix("mute_")]))
    else:
        sim = Simulator(
            trial.case, plant=trial.plant, estimator=cart_filters.build_estimator(name)
        )
    row = study.episode(sim, policy, name, metric=_position)
    # 丢弃机器时钟，逐拍记录可在相同软件环境中精确重算。
    row["metrics"].pop("inference_us", None)
    for step in row["trace"]:
        del step["inference_ns"]
    row.update(case_id=sample.key, block=sample.block, group=sample.group)
    row["points"] = points(row)
    row["terminal"] = terminal(row)
    return row


def _record(file: TextIO, row: dict, verify: bool) -> None:
    """将回合 row 写入文件 file，verify 为真则逐行检查原始记录并报告差异。"""
    expected = encode(row) + "\n"
    if verify:
        if file.readline() != expected:
            raise ValueError(
                f"逐拍复算不一致：{row['case_id']} {row.get('controller_id', '')}"
            )
    else:
        file.write(expected)


def _collect(
    samples: tuple[Sample, ...],
    policy: MatrixLQR,
    spec: dict,
    files: dict[str, TextIO],
    verify: bool,
) -> list[dict]:
    """遍历 samples，按 spec 用 policy 生成两套逐拍记录 files 或只读复算，返回摘要。"""
    briefs = []
    for sample in samples:
        reference = closed_loop(sample, policy, "truth", spec["masks"])
        fixed = replay(sample, reference, policy.gain, spec["methods"])
        _record(files["replay"], fixed, verify)
        names = list(spec["methods"])
        if sample.group in NOISY:
            names.extend("mute_" + key for key in spec["masks"])
        closed = {}
        for name in names:
            if name == "truth":
                row = reference
            else:
                row = closed_loop(sample, policy, name, spec["masks"])
            _record(files["episodes"], row, verify)
            del row["trace"]
            closed[name] = row
        briefs.append(
            {
                "case_id": sample.key,
                "group": sample.group,
                "replay": fixed["errors"],
                "closed": closed,
            }
        )
    if verify and any(f.read(1) for f in files.values()):
        raise ValueError("记录中含有未登记的回合")
    return briefs


def _hashes(folder: Path) -> dict:
    """按目录 folder 分块计算清单、两套轨迹和汇总的 SHA-256 摘要字典。"""
    hashes = study._hashes(folder)
    h = sha256()
    with (folder / "replay.jsonl").open("rb") as file:
        for block in iter(lambda: file.read(65536), b""):
            h.update(block)
    hashes["replay.jsonl"] = h.hexdigest()
    return hashes


def _document(path: Path, data: dict, verify: bool) -> None:
    """向新路径 path 写入数据字典 data，verify 为真时只读对照内容。"""
    if verify:
        if path.read_text(encoding="utf8") != encode(data):
            raise ValueError(f"{path.name} 与登记或复算结果不符")
    else:
        with path.open("x", encoding="utf8") as file:
            file.write(encode(data))


def run(folder: Path, *, verify: bool = False) -> dict:
    """在新目录 folder 执行开发实验，verify 为真时只读完整复算，返回汇总。"""
    spec = registration()
    policy = fixed_lqr()
    samples = plan()
    if verify:
        _document(folder / "checksums.json", _hashes(folder), True)
    else:
        folder.mkdir(parents=True, exist_ok=False)
    _document(folder / "manifest.json", _manifest(samples, policy, spec), verify)
    with ExitStack() as stack:
        files: dict[str, TextIO] = {}
        for key in ("replay", "episodes"):
            path = folder / (key + ".jsonl")
            stream = path.open("r" if verify else "x", encoding="utf8", newline="\n")
            files[key] = stack.enter_context(stream)
        rows = _collect(samples, policy, spec, files, verify)
    summary = summarize(rows, spec)
    _document(folder / "summary.json", summary, verify)
    if not verify:
        _document(folder / "checksums.json", _hashes(folder), False)
    return summary


def main() -> None:
    """无入参。解析命令行，在指定目录生成或复验开发组，不访问旧实验。"""
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="新的开发组目录")
    mode.add_argument("--verify", type=Path, help="只读复算已有目录")
    args = cli.parse_args()
    summary = run(args.out or args.verify, verify=args.verify is not None)
    group = summary["noise"]
    print(f"三档噪声共 {group['n']} 个配对工况，以下为闭环通过数及均分")
    for name, row in group["closed"].items():
        print(name, row["success"], round(row["points"]["total"], 3))


if __name__ == "__main__":
    main()
