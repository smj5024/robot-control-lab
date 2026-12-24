"""预登记独立 MPC 的选优顺序，原评分与成对重采样沿用旧实验。"""

from __future__ import annotations

from math import sqrt
from statistics import fmean

from .gated_stats import report, score
from .stability_trials import END, OFF, WINDOW, starts


def measure(record: dict, reference: list[dict]) -> dict:
    """按逐拍记录 record 和 m33 同工况轨迹 reference 返回评分及补充诊断。"""
    data = score(record, reference)
    trace = record["trace"]
    steps = trace[:END]
    du = [abs(s["delta"]) for s in steps if s["limited"]]
    data.update(
        limited=len(du),
        maximum=max(du, default=0.0),
        full=sqrt(fmean(s["delta"] ** 2 for s in steps[1:]))
        if len(steps) > 1
        else None,
    )
    if record["group"] == "pulse":
        first = next(iter(starts(steps)), None)
        data["break"] = ""
        if first is not None and data["ticks"] < WINDOW:
            # 首次中断时看真实状态，每种轴组合互斥。缺失帧单列。
            index = first + data["ticks"]
            if index >= len(trace):
                data["break"] = "missing"
            else:
                from .benchmarks.cartpole import STABLE_LIMITS

                x = trace[index]["after"]
                data["break"] = (
                    "+".join(
                        k
                        for k, v, b in zip(
                            ("x", "v", "angle", "omega"), x, STABLE_LIMITS, strict=True
                        )
                        if abs(v) > b
                    )
                    or "failed"
                )
        data["withdraw"] = (
            sqrt(fmean(s["delta"] ** 2 for s in steps[OFF : OFF + 15]))
            if len(steps) >= OFF + 15
            else None
        )
    return data


def summarize(
    rows: list[dict], base: list[dict], groups: list[str], spec: dict
) -> dict:
    """按同序逐例 rows 和基线 base、组名 groups、批次 spec 计算完整配对结果。"""
    from collections import Counter

    result = report(rows, base, groups, spec)
    pulse = [r for r in rows if "recovered" in r]
    result["diagnosis"] = dict(
        limited=sum(r["limited"] for r in rows),
        max_limited=max(r["maximum"] for r in rows),
        full=fmean(r["full"] for r in rows)
        if all(r["full"] is not None for r in rows)
        else None,
        withdraw=fmean(r["withdraw"] for r in pulse)
        if all(r["withdraw"] is not None for r in pulse)
        else None,
        first_break=dict(Counter(r["break"] for r in pulse if r["break"])),
    )
    for key in ("success", "recovered", "hold45"):
        pairs = [a[key] - b[key] for a, b in zip(rows, base, strict=True) if key in a]
        result["diagnosis"][key] = [pairs.count(1), pairs.count(-1)]
    return result


def evidence(result: dict) -> dict:
    """从单方法汇总 result 提取足以重建开发选择的数值。"""
    a = result["all"]
    p = result["groups"]["pulse"]
    return dict(
        failure=a["failure"] + a["extra_failure"],
        clean=result["groups"]["clean"]["success"],
        success=a["success"],
        recovered=p["recovered"],
        hold=p["hold45"],
        jitter=a["jitter"],
        post=p["post"],
    )


def issues(item: dict, base: dict) -> list[str]:
    """对比方法 item 与原 m33 的 base 数值，返回未通过的指标名。"""
    checks = {
        "failure": item["failure"] == 0,
        "clean": item["clean"] >= base["clean"],
        "jitter": item["jitter"] <= base["jitter"],
        "post": item["post"] is not None
        and base["post"] is not None
        and item["post"] <= base["post"],
        "recovered": item["recovered"] >= base["recovered"],
        "hold": item["hold"] > base["hold"],
        "success": item["success"] > base["success"],
    }
    return [k for k, ok in checks.items() if not ok]


def choose(data: dict, order: list[str]) -> dict:
    """从开发摘要 data 和候选登记顺序 order 返回唯一复验方法及未过项。"""
    if set(data) != {"m33", *order} or not order:
        raise ValueError("开发候选不完整")
    failed = {k: issues(data[k], data["m33"]) for k in order}

    def rank(name: str) -> tuple:
        """以候选名 name 取联合目标、安全、代价与稳定性优先级。"""
        v = data[name]
        bad = set(failed[name])
        return (
            not bad,
            not bad.intersection({"failure", "clean"}),
            -len(bad.intersection({"jitter", "post", "recovered"})),
            v["hold"],
            v["success"],
            v["recovered"],
            -v["jitter"],
        )

    best = max(order, key=rank)
    return dict(selected=best, diagnostic=bool(failed[best]), failed=failed)
