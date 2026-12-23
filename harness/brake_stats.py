"""以完整镜像块比较三条对照，除首次回稳外，单列此后每拍均稳定的回合。"""

from __future__ import annotations

from statistics import fmean

import numpy as np

from . import mpc_stats, recovery_stats
from .brake_trials import BASES
from .estimation_cases import Sample


def _hold(rows: list[dict]) -> dict:
    """给定某方法全部回合 rows，返回持续数、两个分母的比例、接管和撤力后抖动。"""
    pulse = [r for r in rows if r["group"] == "pulse"]
    recovered = sum(r["first_hold"] is not None for r in pulse)
    stayed = sum(r["sustained"] for r in pulse)
    post = [r["post_du"] for r in pulse if r["post_du"] is not None]
    controlled = rows[0]["controller_id"] not in ("g13", "m33")
    return dict(
        n=len(pulse),
        recovered=recovered,
        sustained=stayed,
        rate=stayed / len(pulse),
        conditional=stayed / recovered if recovered else None,
        last_only=sum(r["last_only"] for r in pulse),
        post_du=fmean(post) if len(post) == len(pulse) else None,
        premature=sum(r["premature"] for r in pulse) if controlled else None,
        false_start=sum(r["premature"] for r in rows if r["group"] != "pulse")
        if controlled
        else None,
        missed=sum(r["missed"] for r in pulse) if controlled else None,
    )


def _effect(a: list[dict], b: list[dict], draws: np.ndarray) -> dict:
    """用外力组配对记录 a、b 和镜像块索引 draws，返回两种持续率的差与区间。"""
    counts = []
    for rows in (a, b):
        values = [(r["sustained"], r["first_hold"] is not None) for r in rows]
        # 每镜像块恰有两个外力回合。条件率逐次重算分母，不能平均块内比例。
        counts.append(np.array(values, dtype=int).reshape(-1, 2, 2).sum(axis=1))
    left, right = counts
    delta = (left[:, 0] - right[:, 0]) / 2
    absolute = [
        float(delta.mean()),
        *np.percentile(delta[draws].mean(1), [2.5, 97.5]).tolist(),
    ]
    x, y = left[draws].sum(axis=1), right[draws].sum(axis=1)
    conditional = None
    if x[:, 1].all() and y[:, 1].all():
        point = (
            left[:, 0].sum() / left[:, 1].sum() - right[:, 0].sum() / right[:, 1].sum()
        )
        diff = x[:, 0] / x[:, 1] - y[:, 0] / y[:, 1]
        conditional = [float(point), *np.percentile(diff, [2.5, 97.5]).tolist()]
    return dict(sustained=absolute, conditional=conditional)


def summarize(
    data: dict[str, list[dict]], samples: tuple[Sample, ...], spec: dict
) -> dict:
    """输入各方法记录 data、完整工况 samples 与批次 spec，返回配对统计和持续率。"""
    if not all(k in data for k in BASES):
        raise ValueError("必须保留 g13、m33 和 r22")
    results = mpc_stats.summarize(data, samples, spec)
    n = spec["pairs"]
    draws = np.random.default_rng(spec["bootstrap"]).integers(n, size=(4000, n))
    tables = {
        k: np.array([mpc_stats._values(r) for r in rows]) for k, rows in data.items()
    }
    pulse = {k: [r for r in rows if r["group"] == "pulse"] for k, rows in data.items()}
    for name, row in results.items():
        row["hold"] = _hold(data[name])
        if row["hold"]["recovered"] != row["all"]["recovered"]:
            raise ValueError("恢复数与原协议不符")
        paired = {}
        for base in BASES:
            diff = mpc_stats._paired(tables[name], tables[base], draws)
            diff["relative_to"] = base
            diff["pulse"] = recovery_stats._pulse(pulse[name], pulse[base], draws)
            diff["effects"].update(_effect(pulse[name], pulse[base], draws))
            paired[base] = diff
        row["paired"] = paired
    return results


def issues(candidate: dict, baseline: dict) -> list[str]:
    """给定候选和对照统计字典 candidate、baseline，返回逐项不合格原因。"""
    row, ref = candidate["all"], baseline["all"]
    hold, target = candidate["hold"], baseline["hold"]
    failures = []
    if row["failure"]:
        failures.append("failure")
    if hold["false_start"] or hold["premature"]:
        failures.append("trigger")
    if candidate["groups"]["clean"]["success"] < baseline["groups"]["clean"]["success"]:
        failures.append("clean")
    for k in ("theta_rad", "omega_rad_s"):
        if row[k] > 1.0025 * ref[k]:
            failures.append(k)
    for k in ("v_over", "du_N"):
        if row[k] > ref[k]:
            failures.append(k)
    if (
        hold["post_du"] is None
        or target["post_du"] is None
        or hold["post_du"] > target["post_du"]
    ):
        failures.append("post_du")
    if row["recovered"] < ref["recovered"]:
        failures.append("recovered")
    if hold["sustained"] < target["sustained"]:
        failures.append("sustained")
    if row["success"] <= ref["success"]:
        failures.append("success")
    if row["x_over"] >= ref["x_over"]:
        failures.append("x_over")
    return failures


def select(results: dict) -> str:
    """以开发汇总 results 选一个研究对象。未同时满足全部条件仅可诊断。"""
    eligible = []
    for name, row in results.items():
        if name in BASES:
            continue
        failed = {k for b in BASES for k in issues(row, results[b])}
        if not failed.intersection(
            {"failure", "clean", "theta_rad", "omega_rad_s", "trigger"}
        ):
            eligible.append(name)
    if not eligible:
        raise ValueError("无可用的安全候选")

    def rank(name: str) -> tuple:
        """按名称 name 查开发成绩，返回三对照通过情况和以 m33 为主的排序键。"""
        row = results[name]
        failed = {k for b in BASES for k in issues(row, results[b])}
        primary = issues(row, results["m33"])
        # 回中以外沿用 m33，先守住原有平稳性与恢复能力，再看车位与成功。
        lost = sum(k not in ("success", "x_over") for k in primary)
        v = row["all"]
        return (
            not failed,
            -lost,
            -len(primary),
            row["hold"]["sustained"],
            v["success"],
            v["recovered"],
            -v["x_over"],
            -v["v_over"],
            -v["du_N"],
        )

    return max(eligible, key=rank)
