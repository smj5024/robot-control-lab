"""倒立摆五项评分与分组配对比较。工况之间共享初态，整块抽样。"""

from __future__ import annotations

import random
from collections import Counter
from math import isclose, isfinite
from statistics import fmean, quantiles

from harness.benchmarks.cartpole import CONTROL_HZ, DURATION_S, STABLE_LIMITS
from robot_control_lab.cases import GROUPS
from robot_control_lab.study import SEEDS

BASES = ("pid", "lqr", "scheduled")
_NETWORKS = {f"{method}-{s}" for method in ("ppo", "sac") for s in SEEDS}
_REQUIRED = {*BASES, "old-pid", "old-lqr", "zoh-default"} | _NETWORKS
_RAW = {"raw-" + key for key in _NETWORKS}
_WEIGHTS = dict(success=25.0, tracking=40.0, settling=15.0, effort=10.0, slew=10.0)
_UNITS = {
    "rmse": "rad",
    "max_error": "rad",
    "last_error": "rad",
    "final_half_second_mae": "rad",
    "position_rmse_m": "m",
    "settling_s": "s",
    "recovery_s": "s",
    "effort": "N²·s",
    "slew_rms": "N/s",
    "saturation_rate": "1",
    "inference_us": "µs",
}
_SEED = 20261216
_DRAWS = 2000


def _number(value: object) -> float:
    """检查指标或分项 value (int 或 float) 是非负有限数，返回浮点值。"""
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError("指标或分项无效")
    if not isfinite(value) or value < 0:
        raise ValueError("指标或分项无效")
    return float(value)


def _tracking(step: dict) -> float:
    """按 step 中真值相对各自稳定带的偏差，返回本拍四轴平均跟踪分数比例。"""
    x, v, angle, omega = step["state_after"]
    position, tilt = step["next_target"]
    errors = (x - position, v, angle - tilt, omega)
    if not all(isfinite(e) for e in errors):
        raise ValueError("真值误差必须有限")
    return fmean(
        1 / (1 + (e / scale) ** 2)
        for e, scale in zip(errors, STABLE_LIMITS, strict=True)
    )


def points(row: dict) -> dict[str, float]:
    """输入保留轨迹的回合字典 row，返回五项加权得分与百分制总分。"""
    status = row["status"]
    if status == "failure":
        # 提前中断没有完整控制代价，短轨迹不能靠推力少获得高分。
        return dict.fromkeys((*_WEIGHTS, "total"), 0.0)
    trace, metrics = row["trace"], row["metrics"]
    if status not in ("success", "timeout") or len(trace) != DURATION_S * CONTROL_HZ:
        raise ValueError("成功或超时必须完成整个回合")
    success = status == "success"
    settle = _number(metrics["settling_s"]) if success else DURATION_S
    if settle > DURATION_S:
        raise ValueError("稳定时间超过时限")
    # 6 N²·s 对应 6 秒内均方根力 1 N。15 N/s 对应每拍变化 1 N。
    ratios = {
        "success": float(success),
        "tracking": fmean(_tracking(step) for step in trace),
        "settling": 1 - settle / DURATION_S,
        "effort": 1 / (1 + _number(metrics["effort"]) / 6),
        "slew": 1 / (1 + (_number(metrics["slew_rms"]) / 15) ** 2),
    }
    result = {key: weight * ratios[key] for key, weight in _WEIGHTS.items()}
    return {**result, "total": sum(result.values())}


def _validate(row: dict) -> None:
    """检查删去轨迹的回合 row (dict) 中结局、分项边界和总分。"""
    status, parts = row["status"], row["points"]
    if status not in ("success", "timeout", "failure"):
        raise ValueError("回合结局无效")
    if parts.keys() != _WEIGHTS.keys() | {"total"} or any(
        _number(parts[k]) > maximum for k, maximum in _WEIGHTS.items()
    ):
        raise ValueError("分项得分无效")
    total = _number(parts["total"])
    if (
        not isclose(total, sum(parts[k] for k in _WEIGHTS), rel_tol=1e-12)
        or parts["success"] != _WEIGHTS["success"] * (status == "success")
        or (status != "success" and parts["settling"])
        or (status == "failure" and total)
    ):
        raise ValueError("得分与回合结局或分项不符")


def _index(rows: list[dict]) -> dict[str, dict[int, dict]]:
    """将回合列表 rows 按策略和种子索引，核对完整开发组或完整保留组。"""
    pool: dict[str, dict[int, dict]] = {}
    for row in rows:
        trials = pool.setdefault(row["controller_id"], {})
        seed = row["seed"]
        if type(seed) is not int or seed in trials:
            raise ValueError("种子无效或工况重复")
        trials[seed] = row
    if set(pool) != _REQUIRED | _RAW:
        raise ValueError("对照控制器不完整")
    reference = pool["pid"]
    start = min(reference)
    size = {83000: 16, 93000: 24}.get(start)
    if size is None:
        raise ValueError("未登记的工况起点")
    plan = {
        start + 100 * i + j: group
        for i, group in enumerate(GROUPS)
        for j in range(size)
    }
    if reference.keys() != plan.keys():
        raise ValueError("配对工况缺失或混入其他组")
    for j in range(0, size, 2):
        left = reference[start + j]["initial_state"]
        right = reference[start + j + 1]["initial_state"]
        if len(left) != 4 or tuple(-v for v in left) != tuple(right):
            raise ValueError("配对初态必须镜像对称")
    for trials in pool.values():
        if trials.keys() != plan.keys():
            raise ValueError("配对工况缺失或混入其他组")
        for seed, group in plan.items():
            row = trials[seed]
            initial = reference[start + seed % 100]["initial_state"]
            if row["scenario"] != group or row["initial_state"] != initial:
                raise ValueError("工况分组或初态不匹配")
    return pool


def _metrics(rows: list[dict]) -> dict:
    """按回合列表 rows 汇总原始指标均值、有效样本数和外扰未恢复次数。"""
    means: dict[str, float | None] = {}
    counts = {}
    for key in _UNITS:
        values = (r["metrics"].get(key) for r in rows)
        valid = [_number(x) for x in values if x is not None]
        means[key] = fmean(valid) if valid else None
        counts[key] = len(valid)
    disturbed = sum(r["scenario"] == "disturbance" for r in rows)
    return {
        "metrics": means,
        "metric_counts": counts,
        "disturbance_n": disturbed,
        "recovery_missing": disturbed - counts["recovery_s"],
    }


def aggregate(rows: list[dict], name: str, group: str = "all") -> dict:
    """对单策略 name 的回合列表 rows 筛选工况名 group，返回结局与得分字典。"""
    if group != "all":
        rows = [r for r in rows if r["scenario"] == group]
    if not rows:
        raise ValueError("没有对应工况")
    for row in rows:
        _validate(row)
    counts = Counter(r["status"] for r in rows)
    bounds = sum(r["reason"] == "out_of_bounds" for r in rows)
    return {
        "controller": name,
        "group": group,
        "n": len(rows),
        "success": counts["success"],
        "success_rate": counts["success"] / len(rows),
        "timeout": counts["timeout"],
        "failure": counts["failure"],
        "out_of_bounds": bounds,
        "policy_errors": counts["failure"] - bounds,
        "points": {
            k: fmean(r["points"][k] for r in rows) for k in (*_WEIGHTS, "total")
        },
        **_metrics(rows),
    }


def _pair(
    pool: dict[str, dict[int, dict]], name: str, base: str, draws: list[list[int]]
) -> dict:
    """用索引 pool、策略名 name、基准名 base 和抽样编号表 draws 返回配对差值。"""
    actor, other = pool[name], pool[base]
    keys = sorted(actor)
    left = {k for k in keys if actor[k]["status"] == "success"}
    right = {k for k in keys if other[k]["status"] == "success"}
    common = sorted(left & right)
    # 每块含相同幅值的左右初态及各自四个工况。网络种子各自比较。
    blocks: list[list[float]] = [[] for _ in range(len(keys) // (2 * len(GROUPS)))]
    for k in keys:
        diff = actor[k]["points"]["total"] - other[k]["points"]["total"]
        blocks[(k % 100) // 2].append(diff)
    means = [fmean(block) for block in blocks]
    samples = [fmean(means[i] for i in draw) for draw in draws]
    cuts = quantiles(samples, n=40, method="inclusive")
    result = {
        "controller": name,
        "baseline": base,
        "n": len(keys),
        "both": len(common),
        "only_controller": len(left - right),
        "only_baseline": len(right - left),
        "neither": len(keys) - len(left | right),
        "mean_delta": fmean(means),
        "ci95": [cuts[0], cuts[-1]],
        "common_means": {
            key: _metrics([trials[k] for k in common])["metrics"] if common else {}
            for key, trials in (("controller", actor), ("baseline", other))
        },
    }
    for key, trials in (("controller", actor), ("baseline", other)):
        counts = Counter(r["status"] for r in trials.values())
        for status in ("success", "timeout", "failure"):
            result[f"{key}_{status}"] = counts[status]
        result[f"{key}_out_of_bounds"] = sum(
            r["reason"] == "out_of_bounds" for r in trials.values()
        )
    return result


def summarize(rows: list[dict]) -> dict:
    """输入已计分回合列表 rows，返回全组及分组汇总和逐种子配对区间。"""
    pool = _index(rows)
    blocks = len(pool["pid"]) // (2 * len(GROUPS))
    rng = random.Random(_SEED)
    draws = [rng.choices(range(blocks), k=blocks) for _ in range(_DRAWS)]
    names = [*BASES, *sorted(pool.keys() - set(BASES))]
    return {
        "units": _UNITS.copy(),
        "by_controller": [
            aggregate(list(pool[name].values()), name, group)
            for name in names
            for group in ("all", *GROUPS)
        ],
        "pairs": [
            _pair(pool, name, base, draws)
            for name in names
            for base in BASES
            if name != base
        ],
        "bootstrap": {
            "blocks": blocks,
            "draws": _DRAWS,
            "seed": _SEED,
            "percentiles": [2.5, 97.5],
            "unit": "同一对镜像初态的四类工况",
        },
    }
