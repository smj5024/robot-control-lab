"""用合成回合验证倒立摆估计统计，不运行整定或留出组。"""

from __future__ import annotations

import pytest

from harness.estimation_score import FIELDS
from harness.kalman_stats import summarize

_GROUPS = ["clean", "noise10", "noise15", "noise20", "changed", "pulse"]
_METHODS = ["kf", "current", "tuned"]


def _row(group: str, index: int) -> dict:
    """以组名 group 和编号 index 生成一个含三条闭环与回放误差的配对工况字典。"""
    seed = 101 + index
    key = f"{group}-{seed}"
    theta = (-1) ** index * (1 + index // 2) / 10
    scenario = {"clean": "nominal", "changed": "parameters", "pulse": "disturbance"}
    recovery: dict[str, list[int | None]] = {
        "kf": [2, None, 3, 4],
        "current": [None] * 4,
        "tuned": [1, 1, 1, None],
    }
    passed = {"kf": [1, 3], "current": [0, 2], "tuned": [0, 1, 2]}
    closed = {}
    replay = {}
    for name in _METHODS:
        success = index in passed[name]
        part = 25.0 if success else 0.0
        elapsed = recovery[name][index] if group == "pulse" else None
        closed[name] = {
            "case_id": key,
            "group": group,
            "block": index // 2,
            "controller_id": name,
            "seed": seed,
            "initial_state": (0.0, 0.0, theta, 0.0),
            "scenario": scenario.get(group, "noise"),
            "status": "success" if success else "timeout",
            "reason": "stable_at_horizon" if success else "step_limit",
            "metrics": {"recovery_s": elapsed},
            "points": dict(
                success=part, tracking=0, settling=0, effort=0, slew=0, total=part
            ),
            "terminal": {
                "peak_m_s": 0.0,
                "outside": [not success, False, False, False],
            },
        }
        replay[name] = dict.fromkeys(FIELDS, 1.0)
    replay["tuned"]["theta_rad"] = [0, 4, 1, 1][index]
    replay["tuned"]["omega_rad_s"] = [0, 0, 1, 1][index]
    return {"case_id": key, "group": group, "replay": replay, "closed": closed}


def _rows() -> list[dict]:
    """无入参。返回两个镜像块，刻意按组而非块排序。"""
    return [_row(group, i) for group in _GROUPS for i in range(4)]


def test_block_intervals() -> None:
    """无入参。验证两个基准、差值方向和整块重采样的区间，打乱顺序不改变结果。"""
    rows = _rows()
    result = summarize(rows, _METHODS, _GROUPS, 2, 55)
    assert result == summarize(rows[::-1], _METHODS, _GROUPS, 2, 55)
    assert result["all"]["n"] == 24
    assert result["noise"]["n"] == 12
    assert result["noise"]["replay"]["tuned"]["theta_rad"] == 1.5
    summary = result["noise"]["closed"]["tuned"]
    assert summary["success"] == 9 and summary["timeout"] == 3
    vs = summary["vs_kf"]
    assert vs["baseline"] == "kf"
    assert vs["only_method"] == 6 and vs["only_baseline"] == 3
    assert vs["delta_rate_score"] == [0.25, 6.25]
    assert summary["vs_current"]["only_baseline"] == 0
    # 摆角差按单例是 -1、3、0、0，按镜像块是 1 和 0。区间不能超出块均值。
    assert vs["replay"]["theta_rad"] == {"delta": 0.5, "ci95": [0, 1]}
    assert vs["replay"]["omega_rad_s"] == {"delta": -0.5, "ci95": [-1, 0]}
    assert result["all"]["closed"]["tuned"]["vs_kf"]["replay"] == vs["replay"]


def test_joint_recovery() -> None:
    """无入参。恢复率以全组为分母，恢复时间只算共同恢复，空集不能当作零秒。"""
    result = summarize(_rows(), _METHODS, _GROUPS, 2, 55)
    row = result["pulse"]["closed"]["tuned"]
    assert row["metric_counts"]["recovery_s"] == 3 and row["recovery_missing"] == 1
    assert row["vs_kf"]["recovery"] == {
        "both": 2,
        "delta_s": -1.5,
        "delta_rate": 0.0,
        "ci95_rate": [-0.5, 0.5],
    }
    vs = row["vs_current"]["recovery"]
    assert vs["both"] == 0 and vs["delta_s"] is None
    assert vs["delta_rate"] == 0.75
    assert "recovery" not in result["noise"]["closed"]["tuned"]["vs_kf"]


def test_incomplete_pairs() -> None:
    """无入参。拒绝缺失、重复、跨方法错配、同种子起点变化及镜像失配。"""
    rows = _rows()
    for broken in (rows[:-1], [*rows[:-1], rows[0]]):
        with pytest.raises(ValueError):
            summarize(broken, _METHODS, _GROUPS, 2, 55)
    for field in ("closed", "replay"):
        rows = _rows()
        del rows[0][field]["tuned"]
        with pytest.raises(ValueError):
            summarize(rows, _METHODS, _GROUPS, 2, 55)
    for field, value in (("case_id", "wrong"), ("seed", 0), ("block", 1)):
        rows = _rows()
        rows[0]["closed"]["tuned"][field] = value
        with pytest.raises(ValueError, match="错配"):
            summarize(rows, _METHODS, _GROUPS, 2, 55)
    rows = _rows()
    for row in rows[::4]:
        for trial in row["closed"].values():
            trial["initial_state"] = (0.0, 0.0, 0.9, 0.0)
    with pytest.raises(ValueError, match="不对称"):
        summarize(rows, _METHODS, _GROUPS, 2, 55)
    rows = _rows()
    for trial in rows[4]["closed"].values():
        trial["initial_state"] = (0.0, 0.0, 0.9, 0.0)
    with pytest.raises(ValueError, match="错配"):
        summarize(rows, _METHODS, _GROUPS, 2, 55)
