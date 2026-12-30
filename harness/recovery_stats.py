"""按同一批镜像块分别与 g13、m33 比较，报告恢复和推力平稳性。"""

from __future__ import annotations

from statistics import fmean

import numpy as np

from . import mpc_stats
from .estimation_cases import Sample

BASES = ("g13", "m33")


def _pulse(rows: list[dict], reference: list[dict], draws: np.ndarray) -> dict:
    """以外力回合 rows、对照 reference 和抽样索引 draws 计算恢复与力差统计。"""
    gained = lost = 0
    times = []
    changes = []
    for row, base in zip(rows, reference, strict=True):
        a = row["metrics"]["recovery_s"]
        b = base["metrics"]["recovery_s"]
        gained += int(a is not None and b is None)
        lost += int(b is not None and a is None)
        if a is not None and b is not None:
            times.append(a - b)
        if row["post_du"] is not None and base["post_du"] is not None:
            changes.append(row["post_du"] - base["post_du"])
    ci = None
    if len(changes) == len(rows):
        blocks = np.array(changes).reshape(-1, 2).mean(1)
        ci = np.percentile(blocks[draws].mean(1), [2.5, 97.5]).tolist()
    return dict(
        gained=gained,
        lost=lost,
        common=len(times),
        common_time_delta_s=fmean(times) if times else None,
        post_du_n=len(changes),
        post_du_delta=fmean(changes) if changes else None,
        post_du_interval=ci,
    )


def summarize(
    data: dict[str, list[dict]], samples: tuple[Sample, ...], spec: dict
) -> dict:
    """输入逐回合 data、配对样本 samples 及批次 spec，返回两组对照的指标和区间。"""
    if not all(b in data for b in BASES):
        raise ValueError("需要两条冻结对照")
    out = mpc_stats.summarize(data, samples, spec)
    n = spec["pairs"]
    draws = np.random.default_rng(spec["bootstrap"]).integers(n, size=(4000, n))
    tables = {
        k: np.asarray([mpc_stats._values(r) for r in rows]) for k, rows in data.items()
    }
    pulse = {k: [r for r in rows if r["group"] == "pulse"] for k, rows in data.items()}
    for name, rows in data.items():
        current = out[name]
        if len(pulse[name]) != 2 * n:
            raise ValueError("外力组数量不符")
        diffs = {"g13": current.pop("paired")}
        diffs["m33"] = mpc_stats._paired(tables[name], tables["m33"], draws)
        for base in BASES:
            diffs[base]["relative_to"] = base
            diffs[base]["pulse"] = _pulse(pulse[name], pulse[base], draws)
        current["paired"] = diffs
        post = [r["post_du"] for r in pulse[name] if r["post_du"] is not None]
        current["diagnosis"] = dict(
            post_du=fmean(post) if post else None,
            post_n=len(post),
            detected=sum(r["shock_seen"] for r in pulse[name]),
            other_detected=sum(r["shock_seen"] for r in rows if r["group"] != "pulse"),
            recovering=sum(r["recover_steps"] > 0 for r in pulse[name]),
            other_recovering=sum(
                r["recover_steps"] > 0 for r in rows if r["group"] != "pulse"
            ),
            recover_steps=sum(r["recover_steps"] for r in pulse[name]),
        )
    return out


def issues(candidate: dict, baseline: dict) -> list[str]:
    """用候选 candidate 和基准 baseline 的同批数据，返回未满足的性能条件。"""
    row, ref = candidate["all"], baseline["all"]
    failed = []
    if row["failure"]:
        failed.append("failure")
    if candidate["groups"]["clean"]["success"] < baseline["groups"]["clean"]["success"]:
        failed.append("clean")
    for key in ("success", "recovered"):
        if row[key] <= ref[key]:
            failed.append(key)
    if row["x_over"] >= ref["x_over"]:
        failed.append("x_over")
    for key in ("v_over", "du_N"):
        if row[key] > ref[key]:
            failed.append(key)
    for key in ("theta_rad", "omega_rad_s"):
        if row[key] > 1.0025 * ref[key]:
            failed.append(key)
    return failed


def select(results: dict) -> str:
    """仅由开发统计 results 排序并返回唯一研究对象，未达标只能用于诊断。"""
    safe = []
    for name, row in results.items():
        if name in BASES:
            continue
        failures = {k for b in BASES for k in issues(row, results[b])}
        if not failures.intersection({"failure", "clean", "theta_rad", "omega_rad_s"}):
            safe.append(name)
    if not safe:
        raise ValueError("没有保持安全与估计精度的可用方案")

    def rank(name: str) -> tuple:
        """按方法名 name 返回达标数、恢复和成功等排序键，同值按登记顺序。"""
        found = {k for b in BASES for k in issues(results[name], results[b])}
        row = results[name]["all"]
        # 五项必须分别与两基准比较。同一项只计一次，不能用成功率抵消退步。
        return (
            -len(found),
            row["recovered"],
            row["success"],
            -row["x_over"],
            -row["v_over"],
            -row["du_N"],
            row["points"],
        )

    return max(safe, key=rank)
