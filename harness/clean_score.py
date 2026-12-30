"""预登记排序规则及配对复验。失败全数计入分母，不比较提前倒下的短轨迹均值。"""

from __future__ import annotations

from statistics import fmean

import numpy as np

from .clean_cases import GROUPS

METRICS = ("position_cm", "angle_deg", "settle_s", "delta_n", "energy", "peak_n")
NAMES = (
    "全部工况",
    "初始摆角",
    "初始车位",
    "初始车速",
    "初始角速度",
    "小车质量",
    "摆杆长度",
    "外力冲击",
    "推力受限",
    "力差受限",
    "窄轨",
)


def counts(rows: list[dict]) -> dict:
    """从同一方法所有回合 rows 统计成功、越界、超时、错误和实际约束拍数。"""
    kinds = ("success", "failed", "timeout", "error")
    sums = {k: sum(r["status"] == k for r in rows) for k in kinds}
    if sum(sums.values()) != len(rows) or not rows:
        raise ValueError("缺少回合或存在未知状态")
    sums["n"] = len(rows)
    sums["constrained"] = sum(r["constrained"] for r in rows)
    sums["fallbacks"] = sum(r["fallbacks"] for r in rows)
    return sums


def ranking(rows: list[dict], normalizers: dict) -> tuple:
    """对开发集 rows 按错误、未成功、越界和归一代价排序，返回越小越好的元组。"""
    summary = counts(rows)
    # 成功回合中按固定物理量尺度等权比较。失败已经在代价之前参与排序。
    good = [r for r in rows if r["status"] == "success"]
    cost = (
        fmean(
            fmean(row[key] / scale for key, scale in normalizers.items())
            for row in good
        )
        if good
        else None
    )
    return (summary["error"], len(rows) - len(good), summary["failed"], cost)


def paired(records: dict[str, list[dict]], bootstrap: dict) -> list[dict]:
    """按三种方法的 records 和 bootstrap 配置，返回各组指标及配对成功率差区间。"""
    methods = ("pid", "lqr", "mpc")
    keys = [r["key"] for r in records["pid"]]
    if len(set(keys)) != len(keys) or any(
        [r["key"] for r in records[m]] != keys for m in methods
    ):
        raise ValueError("工况配对不完整或重复")
    result = []
    rng = np.random.default_rng(bootstrap["seed"])
    for group, label in zip(("all", *GROUPS), NAMES, strict=True):
        ids = [
            i
            for i, r in enumerate(records["pid"])
            if group == "all" or r["group"] == group
        ]
        shared = [
            i for i in ids if all(records[m][i]["status"] == "success" for m in methods)
        ]
        item: dict = dict(id=group, name=label, n=len(ids), common=len(shared))
        for name in methods:
            rows = records[name]
            item[name] = counts([rows[i] for i in ids])
            for k in METRICS:
                item[name][k] = fmean(rows[i][k] for i in shared) if shared else None
            if group == "pulse":
                item[name]["recovered"] = sum(
                    rows[i]["recovery_s"] is not None for i in ids
                )
                item[name]["recovery_s"] = (
                    fmean(rows[i]["recovery_s"] for i in shared) if shared else None
                )
        # 以完整初态块为单位重采样，左右镜像不得当作两个独立样本。
        blocks = sorted({records["pid"][i]["block"] for i in ids})
        draws = rng.integers(len(blocks), size=(bootstrap["samples"], len(blocks)))
        for name in ("pid", "lqr"):
            diff = np.array(
                [
                    int(records["mpc"][i]["status"] == "success")
                    - int(records[name][i]["status"] == "success")
                    for i in ids
                ]
            )
            by_block = np.array(
                [
                    np.mean(
                        [
                            diff[j]
                            for j, i in enumerate(ids)
                            if records["pid"][i]["block"] == b
                        ]
                    )
                    for b in blocks
                ]
            )
            ci = np.percentile(100 * by_block[draws].mean(axis=1), [2.5, 97.5])
            item["vs_" + name] = dict(
                won=int(sum(diff > 0)), lost=int(sum(diff < 0)), ci_pp=ci.tolist()
            )
        result.append(item)
    return result
