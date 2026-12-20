"""用两个镜像块的合成数据验证推力抖动、真实车速和 a12 配对统计。"""

from __future__ import annotations

import pytest

from harness.estimation_score import FIELDS
from harness.jitter_stats import summarize

_GROUPS = ["clean", "noise10", "noise15", "noise20", "changed", "pulse"]
_METHODS = ["current", "kf", "adaptive", "candidate"]


def _row(group: str, i: int) -> dict:
    """按组名 group 与序号 i（0 至 3）构造四种方法共用的回放和闭环摘要。"""
    seed = 201 + i
    key = f"{group}-{seed}"
    scenarios = {"clean": "nominal", "changed": "parameters", "pulse": "disturbance"}
    replay = {m: dict.fromkeys(FIELDS, 1.0) for m in _METHODS}
    replay["kf"]["omega_rad_s"] = (1.0, 1.0, 0.0, 0.0)[i]
    closed = {}
    for name in _METHODS:
        candidate = name == "candidate"
        passed = i < 3 if candidate else i in (0, 3)
        score = 25.0 if passed else 0.0
        recovery = (0.5, 1.0, 2.0, None) if candidate else (1.0, None, None, 1.0)
        closed[name] = {
            "case_id": key,
            "controller_id": name,
            "seed": seed,
            "group": group,
            "block": i // 2,
            "scenario": scenarios.get(group, "noise"),
            "initial_state": (0.0, 0.0, (-1) ** i * (1 + i // 2) / 10, 0.0),
            "status": "success" if passed else "timeout",
            "reason": "stable_at_horizon" if passed else "step_limit",
            "metrics": {"recovery_s": recovery[i] if group == "pulse" else None},
            "terminal": {"peak_m_s": 0.0, "outside": [not passed, False, False, False]},
            "points": dict(
                success=score, tracking=0, settling=0, effort=0, slew=0, total=score
            ),
            "jitter": {
                "du_N": (0, 6, 2, 2)[i] if candidate else 2,
                "speed_m_s": (2, 2, 3, 5)[i] if candidate else 2,
                "theta_rad": 0.25 if candidate else 0.75,
                "omega_rad_s": 0.5 if candidate else 0.25,
            },
        }
    return {"case_id": key, "group": group, "closed": closed, "replay": replay}


def _rows() -> list[dict]:
    """无入参。返回按组排列的两个镜像块，共 24 条记录。"""
    return [_row(g, i) for g in _GROUPS for i in range(4)]


def test_paired_statistics() -> None:
    """无入参。核对各组配对方向、整块抽样区间和回放相同但闭环不同的情况。"""
    rows = _rows()
    report = summarize(rows, _METHODS, _GROUPS, 2, 42)
    assert report == summarize(rows[::-1], _METHODS, _GROUPS, 2, 42)
    for group in [*_GROUPS, "noise", "all"]:
        closed = report[group]["closed"]
        row = closed["candidate"]
        assert "vs_current" in row and "vs_kf" in row
        assert row["jitter"] == {
            "du_N": 2.5,
            "speed_m_s": 3,
            "theta_rad": 0.25,
            "omega_rad_s": 0.5,
        }
        vs = row["vs_adaptive"]
        assert vs["baseline"] == "adaptive"
        assert vs["delta_rate_score"] == [0.25, 6.25]
        assert vs["ci95_rate_score"] == [[0, 0.5], [0, 12.5]]
        for key in ("theta_rad", "omega_rad_s"):
            assert vs["replay"][key] == {"delta": 0, "ci95": [0, 0]}
        assert closed["kf"]["vs_adaptive"]["replay"]["omega_rad_s"]["delta"] == -0.5
        assert closed["adaptive"]["vs_adaptive"]["delta_rate_score"] == [0, 0]
        # 单例推力差为 -2、4、0、0，整块均值只有 1、0。
        assert vs["jitter"]["du_N"] == {"delta": 0.5, "ci95": [0, 1]}
        assert vs["jitter"]["speed_m_s"] == {"delta": 1.0, "ci95": [0, 2]}
        assert vs["jitter"]["theta_rad"]["delta"] == -0.5
        assert vs["jitter"]["omega_rad_s"]["delta"] == 0.25
        assert ("recovery" in vs) == (group == "pulse")

    pulse = report["pulse"]["closed"]["candidate"]["vs_adaptive"]
    assert pulse["only_method"] == 2 and pulse["only_baseline"] == 1
    assert pulse["recovery"] == {
        "both": 1,
        "delta_s": -0.5,
        "delta_rate": 0.25,
        "ci95_rate": [0, 0.5],
    }


def test_failed_trial_keeps_its_measurements() -> None:
    """无入参。越界回合的已有测量仍进入抖动分母，末窗指标单独计数。"""
    rows = _rows()
    failure = rows[3]["closed"]["candidate"]
    failure.update(
        status="failure",
        reason="out_of_bounds",
        terminal={"peak_m_s": None, "outside": None},
    )
    failure["jitter"]["du_N"] = 10
    result = summarize(rows, _METHODS, _GROUPS, 2, 42, draws=100)
    row = result["clean"]["closed"]["candidate"]
    assert row["failure"] == 1 and row["tail"]["n"] == 3
    assert row["jitter"]["du_N"] == 4.5
    assert row["vs_adaptive"]["n"] == 4
    assert row["vs_adaptive"]["jitter"]["du_N"]["delta"] == 2.5


def test_incomplete_jitter() -> None:
    """无入参。拒绝缺失 a12、缺少任一闭环指标或均方根值无效的记录。"""
    rows = _rows()
    with pytest.raises(ValueError, match="adaptive"):
        summarize(rows, ["kf", "current", "candidate"], _GROUPS, 2, 42)

    values = rows[3]["closed"]["candidate"]["jitter"]
    del values["du_N"]
    with pytest.raises(ValueError, match="不完整"):
        summarize(rows, _METHODS, _GROUPS, 2, 42)
    for bad in (float("nan"), float("inf"), -0.01, None, True):
        values["du_N"] = bad
        with pytest.raises(ValueError, match="du_N"):
            summarize(rows, _METHODS, _GROUPS, 2, 42)
