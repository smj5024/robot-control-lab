"""只用构造的开发组记录验证评分、完整性与区块重抽样。"""

from __future__ import annotations

import random
from statistics import fmean

import pytest

from harness.benchmarks.cartpole import STABLE_LIMITS
from harness.servo_score import aggregate, points, summarize
from robot_control_lab.cases import GROUPS


def _trial() -> dict:
    """返回控制代价和稳定时间均为半分、真值在稳定带边缘的模拟回合。"""
    step = {
        "state_after": STABLE_LIMITS,
        "next_target": (0.0, 0.0),
        "observation": (0.0,) * 4,
    }
    return {
        "status": "success",
        "metrics": dict(settling_s=3.0, effort=6.0, slew_rms=15.0, inference_us=1.0),
        "trace": [step] * 90,
    }


def test_points() -> None:
    """逐项核对 SI 制半分、满分和超时，观测值与耗时不能参与计分。"""
    row = _trial()
    expected = dict(
        success=25.0, tracking=20.0, settling=7.5, effort=5.0, slew=5.0, total=62.5
    )
    assert points(row) == expected
    row["metrics"]["inference_us"] = 500
    assert points(row) == expected
    row["status"] = "timeout"
    row["metrics"]["settling_s"] = None
    assert points(row) == dict(expected, success=0.0, settling=0.0, total=30.0)
    row = _trial()
    row["trace"][0]["state_after"] = (0.0,) * 4
    row["metrics"].update(settling_s=0.0, effort=0.0, slew_rms=0.0)
    assert points(row)["total"] == 100
    assert not any(points({"status": "failure"}).values())


@pytest.mark.parametrize("axis", range(4))
def test_equal_axes(axis: int) -> None:
    """将第 axis (int) 轴归零半程，其余轴保持半分，平均跟踪分应加 2.5。"""
    row = _trial()
    state = list(STABLE_LIMITS)
    state[axis] = 0.0
    row["trace"][:45] = [dict(row["trace"][0], state_after=state)] * 45
    assert points(row)["tracking"] == 22.5


@pytest.mark.parametrize("bad", [-1, float("inf"), float("nan"), True])
def test_invalid_metric(bad: float) -> None:
    """负数或非有限指标 bad 以及不完整的成功轨迹均不能计分。"""
    row = _trial()
    row["metrics"]["effort"] = bad
    with pytest.raises(ValueError):
        points(row)
    row = _trial()
    row["trace"].pop()
    with pytest.raises(ValueError):
        points(row)


def _rows() -> list[dict]:
    """返回完整的 18 组模拟开发记录，LQR 与 PID 分差按初态成块变化。"""
    names = ["pid", "lqr", "scheduled", "old-pid", "old-lqr", "zoh-default"]
    names += [
        f"{prefix}{method}-{seed}"
        for prefix in ("", "raw-")
        for method in ("ppo", "sac")
        for seed in (11, 22, 33)
    ]
    score = points(_trial())
    rows = []
    for i, group in enumerate(GROUPS):
        for j in range(16):
            for name in names:
                # 同块内有正负抵消项，按回合或按单组抽样会破坏这一性质。
                delta = j // 2 + (-1) ** j + 2 * i - 3 if name == "lqr" else 0
                rows.append(
                    {
                        "seed": 83000 + 100 * i + j,
                        "initial_state": ((j // 2 + 1) * (-1) ** j, 0, 0, 0),
                        "controller_id": name,
                        "scenario": group,
                        "status": "success",
                        "reason": "stable_at_horizon",
                        "points": dict(score, tracking=20 + delta, total=62.5 + delta),
                        "metrics": {
                            "position_rmse_m": 0.1,
                            "recovery_s": 1.0 if group == "disturbance" else None,
                        },
                    }
                )
    return rows


def test_interval() -> None:
    """独立按已知的八组均值重抽，验证 95% 线性插值分位点和种子隔离。"""
    result = summarize(_rows())
    assert len(result["by_controller"]) == 18 * 5
    assert len(result["pairs"]) == 17 * 3
    rows = {(p["controller"], p["baseline"]): p for p in result["pairs"]}
    pair = rows["lqr", "pid"]
    assert pair["n"] == pair["both"] == 64
    assert pair["mean_delta"] == 3.5
    rng = random.Random(20261216)
    samples = sorted(fmean(rng.choices(range(8), k=8)) for _ in range(2000))
    lower = samples[49] * 0.025 + samples[50] * 0.975
    upper = samples[1949] * 0.975 + samples[1950] * 0.025
    assert pair["ci95"] == pytest.approx([lower, upper])
    assert rows["pid", "lqr"]["ci95"] == pytest.approx([-upper, -lower])
    assert rows["sac-33", "scheduled"]["ci95"] == [0, 0]
    assert rows["raw-ppo-11", "lqr"]["n"] == 64


def test_failures() -> None:
    """检查超时保留指标、策略异常和越界各占一回合，恢复缺失只算外扰。"""
    rows = _rows()
    cases = [
        r
        for r in rows
        if r["controller_id"] == "lqr" and r["scenario"] == "disturbance"
    ]
    for row, reason in zip(
        cases[:2], ("out_of_bounds", "policy_reset_error: ValueError"), strict=True
    ):
        row.update(status="failure", reason=reason, metrics={})
        row["points"] = points(row)
    trial = _trial()
    trial["status"] = "timeout"
    trial["metrics"]["settling_s"] = None
    cases[2].update(
        status="timeout",
        reason="step_limit",
        points=points(trial),
        metrics={"position_rmse_m": 0.5},
    )
    summary = aggregate(cases, "lqr")
    assert summary["success_rate"] == 13 / 16
    assert summary["failure"] == 2
    assert summary["out_of_bounds"] == summary["policy_errors"] == 1
    assert summary["recovery_missing"] == 3
    assert summary["metric_counts"]["position_rmse_m"] == 14
    assert summary["metrics"]["position_rmse_m"] == pytest.approx(1.8 / 14)
    pair = next(
        p
        for p in summarize(rows)["pairs"]
        if p["controller"] == "lqr" and p["baseline"] == "pid"
    )
    assert pair["only_baseline"] == 3
    assert pair["both"] == 61
    assert pair["controller_failure"] == 2
    assert pair["common_means"]["controller"]["position_rmse_m"] == pytest.approx(0.1)


@pytest.mark.parametrize(
    "kind", ["seed", "missing", "duplicate", "initial", "group", "controller", "score"]
)
def test_invalid_rows(kind: str) -> None:
    """逐项测试 kind (str) 指定的记录缺失、错配或篡改。"""
    rows = _rows()
    if kind == "seed":
        rows[1]["seed"] = 12001
    elif kind == "missing":
        rows.pop()
    elif kind == "duplicate":
        rows.append(rows[1].copy())
    elif kind == "initial":
        rows[1]["initial_state"] = (0.0,) * 4
    elif kind == "group":
        rows[-1]["scenario"] = "noise"
    elif kind == "score":
        rows[1]["points"]["total"] = 100
    else:
        rows = [r for r in rows if r["controller_id"] != "raw-sac-33"]
    with pytest.raises(ValueError):
        summarize(rows)
