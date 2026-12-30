"""按原初态镜像块统计阶段滤波的多项代价和闭环配对差。"""

from __future__ import annotations

from statistics import fmean

import numpy as np

COUNTS = (
    "success",
    "failure",
    "extra_failure",
    "last15",
    "last45",
    "position",
    "speed",
    "angle",
    "rate",
)
COSTS = ("jitter", "force", "theta_rmse", "omega_rmse")
PULSE = ("recovered", "sustained", "hold8", "hold15", "hold45")


def aggregate(rows: list[dict]) -> dict:
    """给定同组逐例指标 rows，返回成功、失败、越线次数和各回合代价的均值。"""
    data: dict = dict(n=len(rows))
    for k in COUNTS:
        data[k] = sum(r[k] for r in rows)
    for k in COSTS:
        data[k] = fmean(r[k] for r in rows)
    data["speed_p95"] = float(np.percentile([r["peak"] for r in rows], 95))
    if "recovered" in rows[0]:
        for k in PULSE:
            data[k] = sum(r[k] for r in rows)
        n = data["recovered"]
        data.update(
            conditional=data["hold45"] / n if n else None,
            duration=sum(r["ticks"] for r in rows) / n if n else None,
            post=fmean(r["post"] for r in rows)
            if all(r["post"] is not None for r in rows)
            else None,
        )
    return data


def summarize(
    rows: list[dict], reference: list[dict], groups: list[str], spec: dict
) -> dict:
    """按工况 groups 及开发登记 spec 比较 rows 与同序 reference，返回配对区间。"""
    n = spec["pairs"]
    if not len(groups) == len(rows) == len(reference) == 12 * n or any(
        groups[i : i + 6] != groups[:6] for i in range(0, len(groups), 6)
    ):
        raise ValueError("镜像块不完整")
    result = dict(
        all=aggregate(rows),
        groups={g: aggregate(rows[i::6]) for i, g in enumerate(groups[:6])},
    )
    draws = np.random.default_rng(spec["bootstrap"]).integers(n, size=(4000, n))
    effects = {}
    for key in (*COUNTS, *COSTS, *PULSE, "post", "ticks"):
        diffs = [
            a[key] - b[key]
            for a, b in zip(rows, reference, strict=True)
            if a.get(key) is not None and b.get(key) is not None
        ]
        size = 2 if key in (*PULSE, "post", "ticks") else 12
        if len(diffs) != n * size:
            raise ValueError("未能完整配对")
        delta = np.array(diffs).reshape(n, size).mean(axis=1)
        low, high = np.percentile(delta[draws].mean(axis=1), [2.5, 97.5])
        effects[key] = [float(delta.mean()), float(low), float(high)]
    result["effects"] = effects
    return result


def rank(item: dict, ref: dict) -> tuple:
    """由候选 item 与基线 ref 返回预登记的优先级元组，越大越优。"""
    a, b = item["all"], ref["all"]
    pulse, base = item["groups"]["pulse"], ref["groups"]["pulse"]
    safe = (
        not a["failure"]
        and not a["extra_failure"]
        and item["groups"]["clean"]["success"] >= ref["groups"]["clean"]["success"]
    )
    recovery = pulse["recovered"] >= base["recovered"]
    better = a["success"] > b["success"]
    return (
        safe,
        recovery and better and pulse["hold45"] > base["hold45"],
        recovery,
        better,
        pulse["hold45"],
        pulse["sustained"],
        a["success"],
        -a["jitter"],
    )
