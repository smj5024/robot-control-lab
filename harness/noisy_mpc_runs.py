"""运行配对的带噪声 MPC 回合，保存完整轨迹和输入记录，不使用旧输出。"""

from __future__ import annotations

import gzip
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from itertools import chain
from pathlib import Path

from robot_control_lab.impact_filter import ImpactKalman

from .clean_study import digest, encode
from .feedback_cases import NoiseCase
from .feedback_study import simulate
from .noisy_mpc_cases import STATIC, baselines, definitions, schedule
from .noisy_mpc_schedule import LOCAL, PROFILES, SWITCH, make_schedule, run_schedule
from .noisy_mpc_score import describe


def _batch(job: tuple[str, NoiseCase, tuple[str, ...]]) -> list[tuple[dict, str]]:
    """输入组名、工况和方法名元组 job，返回每回合指标与轨迹文本。"""
    group, case, names = job
    methods = baselines() | STATIC
    batch = []
    for method in names:
        if method in PROFILES:
            row, trace = run_schedule(case, make_schedule(case, method))
        else:
            observer = ImpactKalman(scale=case.scale)
            row, trace = simulate(case, methods[method], observer)
        row.update(group=group, seed=case.seed, method=method)
        row.update(describe(row, trace, group == "pulse"))
        batch.append((row, encode(trace)))
    return batch


def _record(
    out: Path, workers: int, split: str, methods: tuple[str, ...]
) -> list[dict]:
    """按批次 split、方法名 methods、进程数 workers 在新目录 out 记录，返回指标列表。"""
    if workers < 1 or len(set(methods)) != len(methods) or not methods:
        raise ValueError("进程数或控制器列表无效")
    baselines.cache_clear()
    baselines()
    cases = schedule(split)
    out.mkdir(parents=True, exist_ok=False)
    manifest = dict(
        split=split,
        definitions=definitions(),
        schedules=dict(local=asdict(LOCAL), switches=SWITCH),
        runner=digest(Path(__file__).resolve()),
        methods=methods,
        cases=[(group, asdict(case)) for group, case in cases],
        columns=[
            "state[4]",
            "measurement[4]",
            "estimate[4]",
            "request",
            "force",
            "next_state[4]",
        ],
    )
    (out / "manifest.json").write_text(encode(manifest), encoding="utf8")
    rows = []
    jobs = [(group, case, methods) for group, case in cases]
    path = out / "traces.jsonl.gz"
    with gzip.open(path, "xt", encoding="utf8") as stream:
        with ProcessPoolExecutor(workers) as pool:
            for row, trace in chain.from_iterable(pool.map(_batch, jobs)):
                row["split"] = split
                rows.append(row)
                stream.write('{"row":' + encode(row) + ',"trace":' + trace + "}\n")
    return rows
