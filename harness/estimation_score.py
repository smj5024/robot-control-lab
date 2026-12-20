"""倒立摆估计实验的分组统计。估计按施力前真值，稳定性按施力后真值。"""

from __future__ import annotations

from math import ceil
from statistics import fmean

import numpy as np

from harness.benchmarks.cartpole import CONTROL_HZ, STABLE_LIMITS
from robot_control_lab.core import Vector
from robot_control_lab.metrics import rms

from .estimation_cases import NOISY
from .servo_score import aggregate

HOLD = ceil(0.5 * CONTROL_HZ)
FIELDS = ("x_m", "v_m_s", "theta_rad", "omega_rad_s", "force_N")


def accuracy(
    states: list[Vector], estimates: list[Vector], gain: Vector
) -> dict[str, float]:
    """对齐施力前真值和估计列表，按 LQR 增益 gain 返回四状态和请求力的 RMSE。"""
    if not states:
        raise ValueError("缺少回放状态")
    errors = []
    for state, obs in zip(states, estimates, strict=True):
        diff = tuple(x - y for x, y in zip(state, obs, strict=True))
        # 固定同一个真值，只对比请求力。限幅、饱和与后续轨迹另在闭环评分。
        force = sum(k * d for k, d in zip(gain, diff, strict=True))
        errors.append((*diff, force))
    return {
        field: rms(col)
        for field, col in zip(FIELDS, zip(*errors, strict=True), strict=True)
    }


def terminal(row: dict) -> dict:
    """输入单次闭环记录 row，给出末窗真实速度峰值和四通道超限标记。"""
    if row["status"] == "failure":
        return {"peak_m_s": None, "outside": None}
    end = row["trace"][-HOLD:]
    peaks = [max(abs(step["state_after"][j]) for step in end) for j in range(4)]
    flags = [peak > limit for peak, limit in zip(peaks, STABLE_LIMITS, strict=True)]
    if any(flags) != (row["status"] == "timeout"):
        raise ValueError("末窗真值与公共仿真结局矛盾")
    return {"peak_m_s": peaks[1], "outside": flags}


def _closed(rows: list[dict], name: str) -> dict:
    """按配置名 name 汇总闭环记录 rows，单列末窗分母，保留失败与超时。"""
    result = aggregate(rows, name)
    # 公共计时仅测控制器，不包含估计耗时，不用于本轮比较。
    result.pop("group")
    for key in ("metrics", "metric_counts"):
        del result[key]["inference_us"]
    valid = [r["terminal"] for r in rows if r["terminal"]["outside"] is not None]
    peaks = [item["peak_m_s"] for item in valid]
    result["tail"] = {
        "n": len(valid),
        "mean_peak_m_s": fmean(peaks) if peaks else None,
        "above": [sum(t["outside"][j] for t in valid) for j in range(4)],
        "speed_only": sum(t["outside"] == [False, True, False, False] for t in valid),
    }
    return result


def _paired(rows: list[dict], reference: list[dict], draws: np.ndarray) -> dict:
    """按对应工况比较 rows 与 reference，draws 每行以镜像初态块重采样。"""
    n = draws.shape[1]
    blocks: list[list[list[float]]] = [[] for _ in range(n)]
    wins = losses = 0
    for row, base in zip(rows, reference, strict=True):
        if row["case_id"] != base["case_id"] or row["block"] != base["block"]:
            raise ValueError("策略间工况不匹配")
        delta = (row["status"] == "success") - (base["status"] == "success")
        wins += int(delta > 0)
        losses += int(delta < 0)
        score = row["points"]["total"] - base["points"]["total"]
        blocks[row["block"]].append([delta, score])
    if not all(blocks) or len({len(b) for b in blocks}) != 1:
        raise ValueError("镜像块不完整")
    means = np.mean(blocks, axis=1)
    sampled = means[draws].mean(axis=1)
    return {
        "n": len(rows),
        "only_method": wins,
        "only_current": losses,
        "delta_rate_score": means.mean(axis=0).tolist(),
        "ci95_rate_score": np.quantile(sampled, [0.025, 0.975], axis=0).T.tolist(),
    }


def summarize(rows: list[dict], spec: dict) -> dict:
    """由有序工况摘要 rows 和登记 spec 汇总回放、闭环与独立通道对照。"""
    methods = spec["methods"]
    blocks = spec["pairs"]
    expected = [
        f"{group}-{spec['measurement_seed'] + j}"
        for j in range(2 * blocks)
        for group in spec["groups"]
    ]
    if [r["case_id"] for r in rows] != expected:
        raise ValueError("工况顺序不一致、缺失或重复")
    boot = spec["bootstrap"]
    draws = np.random.default_rng(boot["seed"]).integers(
        blocks, size=(boot["draws"], blocks)
    )
    groups: dict[str, tuple[str, ...]] = {key: (key,) for key in spec["groups"]}
    groups["noise"] = NOISY
    groups["all"] = tuple(spec["groups"])
    report = {}
    for group, labels in groups.items():
        subset = [r for r in rows if r["group"] in labels]
        replay = {
            name: {key: fmean(r["replay"][name][key] for r in subset) for key in FIELDS}
            for name in methods
        }
        reference = [r["closed"]["current"] for r in subset]
        names = list(methods)
        if set(labels) <= set(NOISY):
            names.extend("mute_" + key for key in spec["masks"])
        closed = {}
        for name in names:
            data = [r["closed"][name] for r in subset]
            closed[name] = _closed(data, name)
            if name not in ("truth", "current"):
                closed[name]["vs_current"] = _paired(data, reference, draws)
        report[group] = {"n": len(subset), "replay": replay, "closed": closed}
    return report
