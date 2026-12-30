"""配对评估 MPC 的回中、抖动和恢复能力，保持原评分与失败判定。"""

from __future__ import annotations

import numpy as np

from .estimation_cases import Sample
from .jitter_stats import _validate_jitter

KEYS = (
    "success",
    "failure",
    "x_over",
    "v_over",
    "theta_over",
    "omega_over",
    "both",
    "recovered",
    "du_N",
    "speed_m_s",
    "theta_rad",
    "omega_rad_s",
    "points",
    "effort",
)


def _values(row: dict) -> list[float]:
    """将回合 row 转为指标列表，超时按原口径计，缺测不冒充零误差。"""
    if row["jitter"] is None:
        raise ValueError("未产生任何控制步，拒绝以缺失数据选优")
    _validate_jitter(row)
    flags = row["terminal"]["outside"] or [False] * 4
    return [
        row["status"] == "success",
        row["status"] == "failure",
        *flags,
        flags[0] and flags[1],
        row["metrics"]["recovery_s"] is not None,
        *(row["jitter"][k] for k in KEYS[8:12]),
        row["points"]["total"],
        row["metrics"]["effort"],
    ]


def _summary(rows: list[dict], table: np.ndarray) -> dict:
    """由同方法回合 rows 和指标矩阵 table 返回计数、均值及限幅检查。"""
    result = {k: int(v) for k, v in zip(KEYS[:8], table[:, :8].sum(0), strict=True)}
    means = dict(zip(KEYS[8:], table[:, 8:].mean(0).tolist(), strict=True))
    tail = [r["terminal"]["peak_m_s"] for r in rows if r["terminal"]["outside"]]
    return dict(
        result,
        **means,
        n=len(rows),
        timeout=sum(r["status"] == "timeout" for r in rows),
        terminal_n=len(tail),
        speed_p95=float(np.percentile(tail, 95)) if tail else None,
        max_du=max(r["max_du"] for r in rows),
        max_planned=max(r["max_planned"] for r in rows),
        steps=sum(r["steps"] for r in rows),
        planned=sum(r["planned"] for r in rows),
        soft_misses=sum(r["soft_misses"] for r in rows),
    )


def _paired(table: np.ndarray, reference: np.ndarray, draws: np.ndarray) -> dict:
    """按镜像块抽样 draws，返回指标矩阵 table 相对 g13 矩阵 reference 的差与区间。"""
    delta = table - reference
    blocks = delta.reshape(draws.shape[1], 12, len(KEYS)).mean(1)
    # 一个块里含六组各两个回合，只有两条外力回合构成恢复率的分母。
    blocks[:, 7] *= 6
    rates = blocks.mean(0)
    lower, upper = np.percentile(blocks[draws].mean(1), [2.5, 97.5], axis=0)
    return dict(
        wins=int((delta[:, 0] > 0).sum()),
        losses=int((delta[:, 0] < 0).sum()),
        relative_to="g13",
        effects={
            key: [float(rates[i]), float(lower[i]), float(upper[i])]
            for i, key in enumerate(KEYS)
        },
    )


def summarize(
    data: dict[str, list[dict]], samples: tuple[Sample, ...], spec: dict
) -> dict:
    """核对按方法分组的 data 与样本 samples，依登记 spec 返回 95% 配对区间。"""
    pairs = spec["pairs"]
    groups = [sample.group for sample in samples[:6]]
    if len(samples) != pairs * 12 or len(set(groups)) != 6:
        raise ValueError("工况数量或分组不完整")
    if len({s.key for s in samples}) != len(samples):
        raise ValueError("存在重复工况")
    draws = np.random.default_rng(spec["bootstrap"]).integers(pairs, size=(4000, pairs))
    tables = {}
    for name, rows in data.items():
        for i, (row, sample) in enumerate(zip(rows, samples, strict=True)):
            if (
                row["controller_id"] != name
                or row["case_id"] != sample.key
                or row["block"] != i // 12
                or row["group"] != groups[i % 6]
                or (
                    row["group"] != "pulse" and row["metrics"]["recovery_s"] is not None
                )
            ):
                raise ValueError("配对工况顺序或恢复记录不符")
        table = np.array([_values(row) for row in rows], dtype=float)
        if not np.isfinite(table).all():
            raise ValueError("非有限指标")
        tables[name] = table
    result = {}
    for name, table in tables.items():
        rows = data[name]
        result[name] = {
            "all": _summary(rows, table),
            "groups": {
                g: _summary(rows[i::6], table[i::6]) for i, g in enumerate(groups)
            },
            "paired": _paired(table, tables["g13"], draws),
        }
    return result


def issues(candidate: dict, baseline: dict) -> list[str]:
    """比较候选 candidate 和 g13 的统计字典 baseline，返回未满足的各项目标。"""
    found = []
    if candidate["groups"]["clean"]["success"] < baseline["groups"]["clean"]["success"]:
        found.append("clean")
    row, ref = candidate["all"], baseline["all"]
    if row["failure"]:
        found.append("failure")
    if row["success"] <= ref["success"]:
        found.append("success")
    if row["recovered"] < ref["recovered"]:
        found.append("recovered")
    if row["du_N"] > ref["du_N"]:
        found.append("du_N")
    for key in ("x_over", "v_over"):
        if row[key] >= ref[key]:
            found.append(key)
    for key in ("theta_rad", "omega_rad_s"):
        if row[key] > 1.0025 * ref[key]:
            found.append(key)
    return found


def select(results: dict) -> str | None:
    """仅由开发统计 results 返回合格候选编号，没有合格项时返回 None。"""

    def rank(name: str) -> tuple:
        """由候选名称 name 返回成功、恢复、两项超限、抖动与原总分排序键。"""
        row = results[name]["all"]
        return (
            row["success"],
            row["recovered"],
            -row["x_over"] - row["v_over"],
            -row["du_N"],
            row["points"],
        )

    eligible = [
        name
        for name, row in results.items()
        if name.startswith("m") and not issues(row, results["g13"])
    ]
    return max(eligible, key=rank, default=None)
