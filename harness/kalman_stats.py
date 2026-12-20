"""倒立摆卡尔曼整定统计。复用原评分，按完整镜像初态块比较两条基准。"""

from __future__ import annotations

from math import isfinite
from statistics import fmean

import numpy as np

from .estimation_cases import NOISY
from .estimation_score import FIELDS, _closed, _paired

_BASES = ("kf", "current")
_SCENARIOS = {
    "clean": "nominal",
    **dict.fromkeys(NOISY, "noise"),
    "changed": "parameters",
    "pulse": "disturbance",
}


def _ordered(
    rows: list[dict], methods: list[str], groups: list[str], pairs: int
) -> list[dict]:
    """按方法名 methods、组名 groups、镜像对数 pairs 核对摘要 rows，返回排序列表。"""
    names = set(methods)
    if len(names) != len(methods) or not names.issuperset(_BASES):
        raise ValueError("方法名重复或缺少基准")
    if set(groups) != _SCENARIOS.keys() or len(groups) != len(_SCENARIOS):
        raise ValueError("需要六个不同的登记工况组")
    if pairs < 1 or len(rows) != 2 * pairs * len(groups):
        raise ValueError("镜像块数量与登记不符")

    # 六组复用同一初态和种子。每个种子应只属于一个块，每组只出现一次。
    seen = set()
    starts: dict[int, tuple] = {}
    blocks: list[set[int]] = [set() for _ in range(pairs)]
    for row in rows:
        key, group = row["case_id"], row["group"]
        if group not in _SCENARIOS or key in seen:
            raise ValueError("工况分组无效或编号重复")
        seen.add(key)
        if row["closed"].keys() != names or row["replay"].keys() != names:
            raise ValueError("回放和闭环的方法不完整")
        base = row["closed"]["kf"]
        seed, block = base["seed"], base["block"]
        if type(seed) is not int or type(block) is not int or not 0 <= block < pairs:
            raise ValueError("种子或镜像块编号无效")
        blocks[block].add(seed)
        start = starts.setdefault(seed, tuple(base["initial_state"]))
        for name, trial in row["closed"].items():
            if (
                key != f"{group}-{seed}"
                or trial["case_id"] != key
                or trial["group"] != group
                or trial["scenario"] != _SCENARIOS[group]
                or trial["controller_id"] != name
                or trial["seed"] != seed
                or trial["block"] != block
                or tuple(trial["initial_state"]) != start
            ):
                raise ValueError("闭环工况、方法或初态错配")
            errors = row["replay"][name]
            if any(not isfinite(errors[f]) or errors[f] < 0 for f in FIELDS):
                raise ValueError("回放均方根误差无效")
    if len(starts) != 2 * pairs or any(len(seeds) != 2 for seeds in blocks):
        raise ValueError("镜像块缺失或种子跨块复用")
    for seeds in blocks:
        a, b = (starts[s] for s in seeds)
        if len(a) != 4 or tuple(-x for x in a) != b:
            raise ValueError("左右初态不对称")
    return sorted(rows, key=lambda r: (r["closed"]["kf"]["block"], r["case_id"]))


def _delta(values: list[float], samples: np.ndarray) -> dict:
    """由逐回合差值 values 和二维块编号表 samples，返回均值及配对 95% 区间。"""
    # 每行是一整块，两侧初态和同源的各档噪声必须一起抽取。
    means = np.reshape(values, (samples.shape[1], -1)).mean(axis=1)
    sampled = means[samples].mean(axis=1)
    return {
        "delta": fmean(values),
        "ci95": np.quantile(sampled, [0.025, 0.975]).tolist(),
    }


def _recovery(rows: list[dict], reference: list[dict], samples: np.ndarray) -> dict:
    """按块表 samples 比较回合 rows 和基准 reference，返回恢复率差和时间差（秒）。"""
    observed: list[float] = []
    elapsed = []
    for row, base in zip(rows, reference, strict=True):
        left = row["metrics"].get("recovery_s")
        right = base["metrics"].get("recovery_s")
        # 是否恢复以脉冲后连续稳定八拍为准，与末窗是否成功分开计算。
        observed.append((left is not None) - (right is not None))
        if left is not None and right is not None:
            elapsed.append(left - right)
    rate = _delta(observed, samples)
    return {
        "both": len(elapsed),
        "delta_s": fmean(elapsed) if elapsed else None,
        "delta_rate": rate["delta"],
        "ci95_rate": rate["ci95"],
    }


def summarize(
    rows: list[dict],
    methods: list[str],
    groups: list[str],
    pairs: int,
    seed: int,
    draws: int = 2000,
) -> dict:
    """汇总回合摘要列表 rows，按方法名 methods、工况名 groups 返回分组统计字典。

    pairs 为镜像对数，seed 和 draws 为重采样种子与次数。差值均为当前方法减基准。
    """
    ordered = _ordered(rows, methods, groups, pairs)
    if draws < 1:
        raise ValueError("重采样次数必须为正")
    samples = np.random.default_rng(seed).integers(pairs, size=(draws, pairs))
    labels: dict[str, tuple[str, ...]] = {g: (g,) for g in groups}
    labels.update(noise=NOISY, all=tuple(groups))
    report = {}
    for group, members in labels.items():
        subset = [r for r in ordered if r["group"] in members]
        data = {m: [r["closed"][m] for r in subset] for m in methods}
        closed = {m: _closed(data[m], m) for m in methods}
        replay = {
            m: {f: fmean(r["replay"][m][f] for r in subset) for f in FIELDS}
            for m in methods
        }
        for name in methods:
            for base in _BASES:
                result = _paired(data[name], data[base], samples)
                # 原字段 only_current 仍保留，另写清楚这次比较的基准是谁。
                result.update(baseline=base, only_baseline=result["only_current"])
                if group == "pulse":
                    result["recovery"] = _recovery(data[name], data[base], samples)
                if group in ("noise", "all"):
                    result["replay"] = {}
                    for f in ("theta_rad", "omega_rad_s"):
                        deltas = [
                            r["replay"][name][f] - r["replay"][base][f] for r in subset
                        ]
                        result["replay"][f] = _delta(deltas, samples)
                closed[name]["vs_" + base] = result
        report[group] = {"n": len(subset), "replay": replay, "closed": closed}
    return report
