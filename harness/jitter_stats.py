"""倒立摆推力抖动统计。新增对固定 a12 的配对差，仍按整对镜像工况重采样。"""

from __future__ import annotations

from math import isfinite
from statistics import fmean

import numpy as np

from . import kalman_stats
from .estimation_cases import NOISY
from .estimation_score import _paired

_JITTER = ("du_N", "speed_m_s", "theta_rad", "omega_rad_s")


def _validate_jitter(trial: dict) -> None:
    """检查闭环回合字典 trial 的四项非负均方根指标，缺失或异常时抛错。"""
    values = trial.get("jitter")
    if not isinstance(values, dict) or values.keys() != set(_JITTER):
        raise ValueError("闭环抖动和估计指标不完整")
    for key, value in values.items():
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not isfinite(value)
            or value < 0
        ):
            raise ValueError(f"闭环指标 {key} 须为非负有限数")


def _compare(subset: list[dict], name: str, group: str, samples: np.ndarray) -> dict:
    """按块索引 samples 汇总 group 组回合 subset，返回方法 name 减 a12 的差。"""
    trials = [r["closed"][name] for r in subset]
    reference = [r["closed"]["adaptive"] for r in subset]
    result = _paired(trials, reference, samples)
    result.update(baseline="adaptive", only_baseline=result["only_current"])
    if group == "pulse":
        result["recovery"] = kalman_stats._recovery(trials, reference, samples)

    # 同输入回放与闭环估计分别统计。即使共享估计器，回放差恒为零也应保留。
    result["replay"] = {}
    for key in ("theta_rad", "omega_rad_s"):
        diffs = [r["replay"][name][key] - r["replay"]["adaptive"][key] for r in subset]
        result["replay"][key] = kalman_stats._delta(diffs, samples)
    result["jitter"] = {}
    for key in _JITTER:
        diffs = [
            row["jitter"][key] - base["jitter"][key]
            for row, base in zip(trials, reference, strict=True)
        ]
        result["jitter"][key] = kalman_stats._delta(diffs, samples)
    return result


def summarize(
    rows: list[dict],
    methods: list[str],
    groups: list[str],
    pairs: int,
    seed: int,
    draws: int = 4000,
) -> dict:
    """输入配对回合列表 rows、方法名 methods、组名 groups，返回各组均值和配对区间。

    pairs 是镜像对数，seed 和 draws 为重采样种子和次数。末段推力增量和真实车速
    分别用 N 和 m/s，闭环全程的两项估计误差用 rad 和 rad/s，均先逐回合计算再平均。
    """
    if "adaptive" not in methods:
        raise ValueError("缺少固定 a12 基准 adaptive")
    ordered = kalman_stats._ordered(rows, methods, groups, pairs)
    for row in ordered:
        for trial in row["closed"].values():
            # 失败回合也使用中止前的有效步，不把缺失指标当作零或丢弃该回合。
            _validate_jitter(trial)

    # 沿用原两条基准与评分，用相同种子和块序列生成第三组配对区间。
    report = kalman_stats.summarize(ordered, methods, groups, pairs, seed, draws)
    samples = np.random.default_rng(seed).integers(pairs, size=(draws, pairs))
    labels: dict[str, tuple[str, ...]] = {g: (g,) for g in groups}
    labels.update(noise=NOISY, all=tuple(groups))
    for group, members in labels.items():
        subset = [r for r in ordered if r["group"] in members]
        for name in methods:
            closed = report[group]["closed"][name]
            closed["jitter"] = {
                key: fmean(r["closed"][name]["jitter"][key] for r in subset)
                for key in _JITTER
            }
            closed["vs_adaptive"] = _compare(subset, name, group, samples)
    return report
