"""分段核算误差、推力抖动和误判。开发集选择时同时约束精度、稳定与恢复。"""

from __future__ import annotations

from statistics import fmean

from .phase_audit import common, periods
from .phase_stats import aggregate, summarize
from .phase_trials import metrics
from .stability_trials import END, OFF

NOISE = ("noise10", "noise15", "noise20")
METHODS = ("hard", "smooth", "unit")


def score(record: dict, baseline: list[dict]) -> dict:
    """从单回合 record 和同工况 a12 轨迹 baseline 计算时段与实际加项统计。"""
    row = metrics(record)
    trace = record["trace"]
    group = record["group"]
    row["periods"] = periods(trace, group)
    if group == "pulse":
        row["common"] = common(baseline, trace)
    if "extra" in trace[0]:
        # 脉冲引起的第一次测量位于下标 31；首个无外力测量位于下标 35。
        applied = [i for i, r in enumerate(trace[:END]) if r["extra"] > 0]
        row["added"] = bool(applied)
        row["confirmed"] = any(r["confirmed"] for r in trace[:END])
        if group == "pulse":
            during = [i for i in applied if END // 3 < i <= OFF]
            row["early"] = any(i <= END // 3 for i in applied)
            row["first"] = during[0] if during else None
            row["after"] = sum(OFF < i <= OFF + 15 for i in applied)
    return row


def details(rows: list[dict], group: str) -> dict:
    """对给定工况 group 的逐例指标 rows 求分段均值、有效例数和同拍保持数。"""
    out: dict = {"mpc_steps": fmean(r["active"] for r in rows)}
    pulse = group == "pulse"
    for label in ("shock", "return") if pulse else ("late",):
        values = [r["periods"][label] for r in rows if label in r["periods"]]
        out[label] = dict(
            n=len(values), rms=[fmean(v) for v in zip(*values, strict=True)]
        )
    if pulse:
        pairs = [r["common"] for r in rows if r["common"] is not None]
        out["common"] = [len(pairs), sum(p[0] for p in pairs), sum(p[1] for p in pairs)]
    if "added" in rows[0]:
        out["added"] = sum(r["added"] for r in rows)
        out["confirmed"] = sum(r["confirmed"] for r in rows)
        if pulse:
            out["early"] = sum(r["early"] for r in rows)
            out["after"] = fmean(r["after"] for r in rows)
            out["first"] = {
                str(i): sum(r["first"] == i for r in rows)
                for i in (*range(END // 3 + 1, OFF + 1), None)
            }
    return out


def report(rows: list[dict], ref: list[dict], groups: list[str], spec: dict) -> dict:
    """配对逐例 rows 与 a12 的 ref，按 groups 和登记 spec 返回分组与区间。"""
    if (
        len(groups) != 12 * spec["pairs"]
        or len(rows) != len(ref)
        or len(ref) != len(groups)
    ):
        raise ValueError("镜像块不完整")
    if any(r.get("post", 0) is None for r in rows + ref):
        # 失败发生在撤力前，不能用零替代缺失的力差，也不能只挑幸存者算区间。
        out = dict(
            all=aggregate(rows),
            groups={g: aggregate(rows[i::6]) for i, g in enumerate(groups[:6])},
            effects={},
        )
    else:
        out = summarize(rows, ref, groups, spec)
    for i, g in enumerate(groups[:6]):
        out["groups"][g].update(details(rows[i::6], g))
    return out


def evidence(result: dict) -> dict:
    """从单方法汇总 result 提取重建选优所需的最少数值，不带原始轨迹。"""
    a, g = result["all"], result["groups"]
    pulse = g["pulse"]
    return dict(
        failed=a["failure"] + a["extra_failure"],
        clean=g["clean"]["success"],
        success=a["success"],
        hold=pulse["hold45"],
        recovered=pulse["recovered"],
        post=pulse["post"],
        all=[a["theta_rmse"], a["omega_rmse"], a["jitter"]],
        **{
            k: g[k]["late"]["rms"] if g[k]["n"] == g[k]["late"]["n"] else []
            for k in NOISE
        },
    )


def reasons(item: dict, base: dict) -> list[str]:
    """比较候选 item 和 a12 的 base 选优数值，返回所有未满足的条件名。"""
    checks = {
        "failure": not item["failed"],
        "clean": item["clean"] >= base["clean"],
        "success": item["success"] > base["success"],
        "hold": item["hold"] > base["hold"],
        "recovered": item["recovered"] >= base["recovered"],
        "post": item["post"] is not None
        and base["post"] is not None
        and item["post"] <= base["post"],
    }
    for group in ("all", *NOISE):
        if not item[group] or not base[group]:
            checks[group] = False
            continue
        for j, key in enumerate(("theta", "omega", "jitter")):
            tolerance = 1 if j == 2 else 1.0025
            checks[f"{group}/{key}"] = item[group][j] <= tolerance * base[group][j]
    return [k for k, ok in checks.items() if not ok]


def decide(data: dict) -> dict:
    """按预定顺序从开发数值 data 返回失败原因和复验对象，未通过则仅诊断。"""
    failed = {k: reasons(data[k], data["a12"]) for k in METHODS}
    eligible = [k for k in METHODS if not failed[k]]

    def priority(k: str) -> tuple:
        """输入方法名 k，返回保持数、成功数、恢复数和反向抖动的优先级。"""
        v = data[k]
        return v["hold"], v["success"], v["recovered"], -v["all"][2]

    return dict(
        failed=failed,
        diagnostic=not eligible,
        selected=max(eligible, key=priority, default="smooth"),
    )
