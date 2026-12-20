"""开发集逐通道消噪。反馈与噪声抽样顺序不变，真实状态只用于诊断。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import pairwise
from math import sqrt
from pathlib import Path
from statistics import fmean

from robot_control_lab import study
from robot_control_lab.core import Vector
from robot_control_lab.innovation import InnovationConfig, InnovationKalman
from robot_control_lab.kalman_noise import CartNoise
from robot_control_lab.precision_study import _position
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.simulation import Simulator

from . import estimation_study as old
from . import innovation_study as previous
from .estimation_cases import NOISY, IdealChannels, Sample, fixed_lqr
from .estimation_score import terminal
from .jitter_cases import SPEC, plan, settings
from .kalman_study import _digest
from .servo_tune import ROOT

MASKS = {
    "full": (),
    "x": (0,),
    "v": (1,),
    "theta": (2,),
    "omega": (3,),
    "pole": (2, 3),
    "all": (0, 1, 2, 3),
}
A12 = "7b437e8d460ec61325b09c0c6bcfa30ada83414b15ebdf0ed488dd19788ce2cc"


def baseline(
    policy: MatrixLQR,
) -> tuple[dict[str, str], CartNoise, InnovationConfig]:
    """核验原反馈器 policy，返回文件摘要、固定 q22 和自适应 a12 配置。"""
    files, q22 = previous.inputs(policy)
    frozen = json.loads(previous.FREEZE.read_bytes())
    if (
        _digest(previous.FREEZE) != A12
        or frozen["sources"] != files
        or frozen["selected"] != "a12"
    ):
        raise ValueError("原自适应滤波器或依赖已变化")
    for path in (
        previous.FREEZE,
        SPEC,
        ROOT / "harness/jitter_cases.py",
        Path(__file__),
    ):
        files[path.relative_to(ROOT).as_posix()] = _digest(path)
    return files, q22, InnovationConfig(**frozen["parameters"])


class Probe(Simulator):
    """开发诊断专用仿真器。sample 提供工况，axes 列出关闭噪声的通道。"""

    def __init__(
        self, sample: Sample, cfg: InnovationConfig, axes: tuple[int, ...]
    ) -> None:
        """在三档纯噪声样本 sample 上按配置 cfg 运行 a12，axes 为通道下标。"""
        if sample.group not in NOISY or sample.trial.case.split != "dev":
            raise ValueError("诊断仅限开发组纯噪声工况")
        self.trial = sample.trial
        self.axes = axes
        super().__init__(
            self.trial.case,
            plant=self.trial.plant,
            estimator=InnovationKalman(cfg),
        )

    def _sample(self, applied: Vector | None = None) -> tuple[Vector, Vector]:
        """按上拍力 applied（N）更新，返回状态估计和目标。首拍力为空。"""
        if self.index == 0:
            self.sensor = IdealChannels(self.trial, self.axes)
        return super()._sample(applied)


def jitter(row: dict) -> dict[str, float]:
    """给定一条闭环记录 row，返回末 30 拍力差、车速和全程两项估计误差。"""
    trace = row["trace"]
    if not trace:
        raise ValueError("尚未施加任何力，不能计算抖动")
    before = [row["initial_state"], *(s["state_after"] for s in trace[:-1])]
    forces = [s["applied"][0] for s in trace]
    # 以新一拍归属窗口，末 30 拍包括进入窗口的那一步变化。首拍无前值。
    changes = [(v - u) ** 2 for u, v in pairwise(forces)]
    data = {
        "du_N": sqrt(fmean(changes[-30:])) if changes else 0.0,
        "speed_m_s": sqrt(fmean(s["state_after"][1] ** 2 for s in trace[-30:])),
    }
    for j, key in ((2, "theta_rad"), (3, "omega_rad_s")):
        data[key] = sqrt(
            fmean(
                (s["observation"][j] - x[j]) ** 2
                for s, x in zip(trace, before, strict=True)
            )
        )
    return data


def crossings(row: dict) -> dict[str, int]:
    """输入开发回合 row，按每个末窗首个超速点统计前四拍同向推力及幅度。"""
    trace = row["trace"]
    for i in range(max(0, len(trace) - 8), len(trace)):
        v = trace[i]["state_after"][1]
        if abs(v) > 0.05:
            # 力方向按超速符号计。四拍内即使没有单次大跳变，也能积累净冲量。
            window = trace[max(i - 3, 0) : i + 1]
            forces = [s["applied"][0] for s in window]
            return {
                "over": 1,
                "same": int(sum(u * v > 0 for u in forces) >= 3),
                "impulse": int(sum(forces) * v > 0),
                "small": int(max(map(abs, forces)) < 0.77),
            }
    return dict.fromkeys(("over", "same", "impulse", "small"), 0)


def investigate(sample: Sample, policy: MatrixLQR, cfg: InnovationConfig) -> list[dict]:
    """逐一消去 sample 各通道噪声，返回同一 policy 和 cfg 的七份记录。"""
    rows = []
    for name, axes in MASKS.items():
        sim = Probe(sample, cfg, axes)
        row = study.episode(sim, policy, name, metric=_position)
        row["metrics"].pop("inference_us", None)
        for step in row["trace"]:
            del step["inference_ns"]
        row.update(case_id=sample.key, group=sample.group)
        row.update(jitter=jitter(row), tail=terminal(row), crossings=crossings(row))
        rows.append(row)
    return rows


def run(folder: Path, workers: int, verify: bool) -> dict:
    """输入目录 folder、进程数 workers 和复验标志 verify，返回通道诊断摘要。"""
    if not 1 <= workers <= 6:
        raise ValueError("进程数应在 1 到 6 之间")
    policy = fixed_lqr()
    files, _, cfg = baseline(policy)
    samples = tuple(s for s in plan("dev") if s.group in NOISY)
    grouped: dict[str, list[dict]] = {k: [] for k in MASKS}
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    info = old._manifest(samples, policy, settings())
    info.update(sources=files, masks=MASKS, purpose="dev_probe")
    old._document(folder / "manifest.json", info, verify)
    worker = partial(investigate, policy=policy, cfg=cfg)
    with (
        ProcessPoolExecutor(workers) as pool,
        (folder / "probe.jsonl").open(
            "r" if verify else "x", encoding="utf8", newline="\n"
        ) as stream,
    ):
        for rows in pool.map(worker, samples):
            for row in rows:
                old._record(stream, row, verify)
                row.pop("trace")
                grouped[row["controller_id"]].append(row)
        if verify and stream.read(1):
            raise ValueError("诊断含多余记录")
    result = {}
    for name, subset in grouped.items():
        result[name] = {
            "n": len(subset),
            "success": sum(r["status"] == "success" for r in subset),
            "failure": sum(r["status"] == "failure" for r in subset),
            **{k: fmean(r["jitter"][k] for r in subset) for k in subset[0]["jitter"]},
            **{
                k: sum(r["crossings"][k] for r in subset)
                for k in subset[0]["crossings"]
            },
        }
    old._document(folder / "summary.json", result, verify)
    return result


def main() -> None:
    """无入参。从命令行读取新目录或复验路径，打印开发诊断摘要。"""
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    cli.add_argument("--workers", type=int, default=1)
    args = cli.parse_args()
    print(run(args.out or args.verify, args.workers, args.verify is not None))


if __name__ == "__main__":
    main()
