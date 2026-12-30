"""用独立批次核验未知冲击下的高频反馈。控制、评分及数值重试复用原实验。"""

from __future__ import annotations

import argparse
import gzip
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import lru_cache
from hashlib import sha256
from math import degrees, sqrt
from pathlib import Path
from random import Random
from statistics import fmean

from robot_control_lab.cart_filter import DEFAULT_FORCE_STD, CartKalman
from robot_control_lab.dense_filter import DenseKalman
from robot_control_lab.impact_filter import ImpactKalman

from .clean_study import digest, encode
from .feedback_cases import NoiseCase
from .feedback_study import LOCK, _inputs, policies, simulate, summarize
from .servo_tune import ROOT


def schedule() -> list[tuple[str, NoiseCase]]:
    """无入参。返回独立的 64 个初态及每个初态的四组配对工况。"""
    result = []
    for i in range(64):
        seed = 82861000 + i
        rng = Random(seed)
        case = NoiseCase(seed, (-1) ** i * rng.uniform(4, 18))
        pulse = rng.choice((-1, 1)) * rng.uniform(1.4, 3.8)
        mass = 1 + rng.choice((-1, 1)) * rng.uniform(0.05, 0.15)
        length = 1 + rng.choice((-1, 1)) * rng.uniform(0.05, 0.15)
        result.extend(
            [
                ("sensor", replace(case, motor=0.0)),
                ("both", case),
                ("pulse", replace(case, pulse=pulse)),
                ("mismatch", replace(case, mass=mass, length=length)),
            ]
        )
    return result


@lru_cache(maxsize=1)
def _verified() -> dict:
    """无入参。各进程核对估计器和三控制器的冻结输入，返回控制参数字典。"""
    selected = json.loads(LOCK.read_bytes())
    if selected != dict(force_std=DEFAULT_FORCE_STD, files=_inputs()):
        raise ValueError("冻结输入或入选参数不符")
    return policies()


def _batch(item: tuple[str, NoiseCase]) -> list[tuple[dict, str]]:
    """按组名与工况 item 运行三个控制器，返回各模式的指标和完整轨迹文本。"""
    group, case = item
    result = []
    for name, spec in _verified().items():
        modes: dict[str, CartKalman | None] = {
            "raw": None,
            "kf": CartKalman(),
            "dense": DenseKalman(),
            "fast": ImpactKalman(),
        }
        for mode, observer in modes.items():
            row, trace = simulate(case, spec, observer)
            row.update(
                split="impact", group=group, seed=case.seed, method=name, mode=mode
            )
            if group == "pulse" and "normalized" in row:
                # 推力作用于第 30 至 33 拍，下一次决策才能观测到结果。
                errors = [degrees(t[11] - t[3]) for t in trace[31:35]]
                row["impact_deg_s"] = sqrt(fmean(x * x for x in errors))
            result.append((row, encode(dict(row=row, trace=trace))))
    return result


def run(out: Path, workers: int = 1) -> dict:
    """输入全新目录 out 和进程数 workers，保存本机轨迹并返回各工况对照字典。"""
    if workers < 1:
        raise ValueError("进程数必须为正")
    _verified.cache_clear()
    _verified()
    cases = schedule()
    files = (
        LOCK,
        Path(__file__).resolve(),
        ROOT / "robot_control_lab/impact_filter.py",
    )
    manifest = dict(
        split="impact",
        files={p.relative_to(ROOT).as_posix(): digest(p) for p in files},
        cases=[(g, asdict(c)) for g, c in cases],
        modes=["raw", "kf", "dense", "fast"],
    )
    out.mkdir(parents=True, exist_ok=False)
    (out / "manifest.json").write_text(encode(manifest), encoding="utf8")
    rows = []
    with gzip.open(out / "traces.jsonl.gz", "xt", encoding="utf8") as log:
        with ProcessPoolExecutor(workers) as pool:
            for batch in pool.map(_batch, cases):
                for row, record in batch:
                    rows.append(row)
                    log.write(record + "\n")
    summary = summarize(rows)
    for method, modes in summary["pulse"].items():
        group = [r for r in rows if r["group"] == "pulse" and r["method"] == method]
        dropped = {r["seed"] for r in group if "impact_deg_s" not in r}
        for mode, stats in modes.items():
            if stats["paired"]:
                stats["impact_deg_s"] = fmean(
                    r["impact_deg_s"]
                    for r in group
                    if r["mode"] == mode and r["seed"] not in dropped
                )
    (out / "summary.json").write_text(encode(summary), encoding="utf8")
    checks = {p.name: sha256(p.read_bytes()).hexdigest() for p in out.iterdir()}
    (out / "checksums.json").write_text(encode(checks), encoding="utf8")
    print("impact", len(rows))
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--workers", default=1, type=int)
    args = parser.parse_args()
    run(args.out, args.workers)
