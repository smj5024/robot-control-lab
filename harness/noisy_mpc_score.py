"""对照带噪倒立摆的控制效果。按种子配对，保留所有失败回合。"""

from __future__ import annotations

from statistics import fmean

import numpy as np

from .benchmarks.cartpole import STABLE_LIMITS

STATUSES = ("success", "timeout", "failed", "error")
METRICS = (
    "delta_n",
    "velocity_cm_s",
    "position_cm",
    "angle_deg",
    "omega_deg_s",
    "whole_n",
    "request_n",
    "peak_n",
    "p95_n",
    "angle_true",
)


def describe(row: dict, trace: list[list[float]], pulse: bool) -> dict:
    """输入回合字典 row、18 列 SI 轨迹 trace 和外力标志 pulse。

    返回力差（N）、真值摆角（度）与持续稳定标志的字典，未跑满返回空字典。
    """
    if row["status"] not in ("success", "timeout") or len(trace) != 90:
        return {}
    data = np.asarray(trace, dtype=float)
    if data.shape != (90, 18) or not np.isfinite(data).all():
        raise ValueError("完整回合必须有 90 拍、每拍 18 个有限数值")

    # 实加力从静止起算。末段 30 次变化包含第 60 拍到第 61 拍的力差。
    force_diff = np.diff(data[:, 13], prepend=0.0)
    request_diff = np.diff(data[-31:, 12])
    hold = False
    if pulse:
        # 第 34 拍结束撤力。仅第一次连续 8 拍达标后再失稳的回合不能计为保持。
        stable = (np.abs(data[34:, 14:18]) <= STABLE_LIMITS).all(axis=1)
        streak = 0
        for i, ok in enumerate(stable):
            streak = streak + 1 if ok else 0
            if streak == 8:
                hold = bool(stable[i + 1 :].all())
                break
    return {
        "whole_n": float(np.sqrt(np.mean(force_diff**2))),
        "request_n": float(np.sqrt(np.mean(request_diff**2))),
        "peak_n": float(np.abs(force_diff).max()),
        "p95_n": float(np.percentile(np.abs(force_diff[-30:]), 95)),
        "angle_true": float(np.degrees(np.sqrt(np.mean(data[-30:, 16] ** 2)))),
        "hold": hold,
    }


def _interval(values: np.ndarray, draws: np.ndarray) -> list[float] | None:
    """按种子取差值矩阵 values 的整行，用整数下标矩阵 draws 返回 95% 区间。

    每列为一组，缺失配对记 NaN。无配对时返回 None，单位同输入差值。
    """
    # 组间可能缺失不同的回合。每轮除以抽到的有效回合数，不能平均各组均值。
    totals = np.nansum(values, axis=1)[draws].sum(axis=1)
    counts = np.isfinite(values).sum(axis=1)[draws].sum(axis=1)
    valid = counts > 0
    if not valid.any():
        return None
    return np.percentile(totals[valid] / counts[valid], [2.5, 97.5]).tolist()


def _summary(
    batch: list[dict],
    base: list[dict],
    paired: list[bool],
    draws: np.ndarray | None,
) -> dict:
    """输入按种子优先排列的回合 batch、基线 base 和共同跑满标志 paired。

    返回计数和均值字典，给定抽样下标矩阵 draws 时附相对基线的差值区间。
    """
    kept = [r for r, ok in zip(batch, paired, strict=True) if ok]
    statuses = [r["status"] for r in batch]
    gains = np.array([int(s == "success") for s in statuses])
    gains -= np.array([int(r["status"] == "success") for r in base])
    result: dict = {s: statuses.count(s) for s in STATUSES}
    result.update(
        n=len(batch),
        paired=len(kept),
        gain=int((gains > 0).sum()),
        loss=int((gains < 0).sum()),
        recovered=sum(r["recovery_s"] is not None for r in batch),
        hold=sum(bool(r.get("hold")) for r in batch),
        exceeded=[sum(bool(r["exceeded"][j]) for r in kept) for j in range(4)],
    )
    for key in METRICS:
        result[key] = fmean(r[key] for r in kept) if kept else None
    if draws is not None:
        changes = np.array(
            [
                r["delta_n"] - b["delta_n"] if ok else np.nan
                for r, b, ok in zip(batch, base, paired, strict=True)
            ]
        )
        shape = (draws.shape[1], -1)
        result["success_ci"] = _interval(100.0 * gains.reshape(shape), draws)
        result["delta_ci"] = _interval(changes.reshape(shape), draws)
    return result


def compare(
    rows: list[dict], methods: list[str], groups: list[str], *, bootstrap: bool = False
) -> dict:
    """按组名 groups 和方法名 methods 汇总配对回合字典列表 rows。

    返回按组、方法索引的字典，all 合并所有组。bootstrap 为真时整块重采样，
    报告各方法减去首个方法的成功率差（百分点）和末段力差均方根差（N）。
    """
    if not methods or not groups or "all" in groups:
        raise ValueError("组和方法均不能为空，all 保留给总体结果")
    if len(set(groups)) != len(groups) or len(set(methods)) != len(methods):
        raise ValueError("组名或方法名重复")
    index = {}
    seeds = set()
    for row in rows:
        group, method, seed = row.get("group"), row.get("method"), row.get("seed")
        if group not in groups or method not in methods or type(seed) is not int:
            raise ValueError("回合组名、方法名或种子无效")
        if row.get("status") not in STATUSES:
            raise ValueError("回合状态无效")
        key = (seed, group, method)
        if key in index:
            raise ValueError("工况和方法重复")
        index[key] = row
        seeds.add(seed)
    if not seeds or len(index) != len(groups) * len(methods) * len(seeds):
        raise ValueError("各组各方法必须包含相同的全部种子")

    draws = None
    if bootstrap:
        rng = np.random.default_rng(83161227)
        draws = rng.integers(len(seeds), size=(4000, len(seeds)))
    results = {}
    for label in [*groups, "all"]:
        scope = groups if label == "all" else [label]
        keys = [(s, g) for s in sorted(seeds) for g in scope]
        batches = {m: [index[s, g, m] for s, g in keys] for m in methods}
        paired = [
            all(r["status"] in ("success", "timeout") for r in sample)
            for sample in zip(*batches.values(), strict=True)
        ]
        results[label] = {
            m: _summary(batch, batches[methods[0]], paired, draws)
            for m, batch in batches.items()
        }
    return results
