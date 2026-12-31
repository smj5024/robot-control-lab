"""用合成轨迹检查带噪 MPC 评分，避免在测试中重跑已冻结的工况。"""

from __future__ import annotations

from math import radians, sqrt

import pytest

np = pytest.importorskip("numpy")


def _row(group: str, method: str, seed: int, status: str, value: float = 1.0) -> dict:
    """用组 group、方法 method、种子 seed、状态 status 和指标 value 返回回合字典。"""
    from harness.noisy_mpc_score import METRICS

    result = dict(group=group, method=method, seed=seed, status=status, recovery_s=None)
    if status in ("success", "timeout"):
        result.update(dict.fromkeys(METRICS, value))
        result.update(hold=False, exceeded=[False] * 4)
    return result


def test_force_and_angle() -> None:
    """无入参。检查力差端点、请求和实加力分列、真值角度单位，断言不符合时失败。"""
    from harness.noisy_mpc_score import describe

    data = np.zeros((90, 18))
    data[:, 13] = 8.0
    data[60:, 13] += np.cumsum([1.0] * 28 + [3.0, 4.0])
    data[60:, 12] = 2.0
    data[-30::2, 16] = radians(-2.0)
    row = {"status": "timeout"}
    result = describe(row, data.tolist(), False)
    assert result == pytest.approx(
        {
            "whole_n": sqrt((8**2 + 28 + 3**2 + 4**2) / 90),
            "request_n": 2 / sqrt(30),
            "peak_n": 8.0,
            "p95_n": 2.1,
            "angle_true": sqrt(2),
            "hold": False,
        }
    )
    assert describe(row, data[:-1].tolist(), False) == {}
    for status in ("failed", "error"):
        assert describe({"status": status}, data.tolist(), True) == {}
    with pytest.raises(ValueError):
        describe(row, data[:, :-1].tolist(), False)
    data[0, 13] = np.nan
    with pytest.raises(ValueError):
        describe(row, data.tolist(), False)


def test_hold_first_recovery() -> None:
    """无入参。撤力后第八拍超限允许稍后恢复，第九拍超限应记首次恢复后失稳。"""
    from harness.noisy_mpc_score import describe

    row = {"status": "success"}
    data = np.zeros((90, 18))
    data[:, 4:12] = 1.0  # 即使测量和估计都有偏差，也只按真值判定保持。
    data[41, 15] = -0.051
    assert describe(row, data.tolist(), True)["hold"]
    data[41, 15] = 0.05
    data[42, 17] = radians(5.01)
    assert not describe(row, data.tolist(), True)["hold"]
    data[42, 17] = 0.0
    assert not describe(row, data.tolist(), False)["hold"]
    data[34::7, 14] = 0.021
    assert not describe({"status": "timeout"}, data.tolist(), True)["hold"]


def test_joint_subset() -> None:
    """无入参。核对三方法共同跑满分母，退出样本仍参与恢复及成功增减计数。"""
    from harness.noisy_mpc_score import compare

    rows = [
        _row("pulse", "old", 1, "timeout"),
        _row("pulse", "new", 1, "success", 2.0),
        _row("pulse", "third", 1, "success"),
        _row("pulse", "old", 2, "success", 4.0),
        _row("pulse", "new", 2, "timeout", 6.0),
        _row("pulse", "third", 2, "success"),
        _row("pulse", "old", 3, "success", 99.0),
        _row("pulse", "new", 3, "success", 99.0),
        _row("pulse", "third", 3, "error"),
        _row("pulse", "old", 4, "failed"),
        _row("pulse", "new", 4, "success"),
        _row("pulse", "third", 4, "success"),
    ]
    rows[1].update(recovery_s=1.1, hold=True)
    rows[4].update(recovery_s=2.0, exceeded=[True, False, True, False])
    rows[9].update(recovery_s=0.8)
    methods = ["old", "new", "third"]
    stats = compare(rows, methods, ["pulse"])
    assert stats["pulse"] == stats["all"]
    old, new, third = stats["all"].values()
    assert old["failed"] == old["recovered"] == third["error"] == 1
    assert old["delta_n"] == 2.5
    assert new["paired"] == 2 and new["n"] == 4
    assert new["delta_n"] == 4 and new["angle_true"] == 4
    assert new["exceeded"] == [1, 0, 1, 0]
    assert new["success"] == 3 and new["timeout"] == 1
    assert new["gain"] == new["recovered"] == 2
    assert new["loss"] == new["hold"] == 1
    assert "success_ci" not in new

    none = compare(rows[-3:], methods, ["pulse"], bootstrap=True)["all"]["new"]
    assert none["paired"] == 0 and none["exceeded"] == [0] * 4
    assert none["delta_n"] is None and none["delta_ci"] is None
    assert none["success_ci"] == [100, 100]


def test_bootstrap_seed_blocks() -> None:
    """无入参。相同种子在两组的胜负和力差恰好相抵，整块抽样后总差仍为零。"""
    from harness.noisy_mpc_score import compare

    rows = []
    groups, methods = ["x", "y"], ["old", "new"]
    for seed in range(4):
        for j, group in enumerate(groups):
            win = (seed + j) % 2
            statuses = ("success", "timeout")
            rows.append(_row(group, "old", seed, statuses[win], 1))
            rows.append(_row(group, "new", seed, statuses[1 - win], 2 * win))
    scores = compare(rows, methods, groups, bootstrap=True)
    assert scores == compare(rows[::-1], methods, groups, bootstrap=True)
    assert scores["all"]["new"]["n"] == 8
    assert scores["all"]["new"]["success_ci"] == [0, 0]
    assert scores["all"]["new"]["delta_ci"] == [0, 0]
    assert scores["x"]["new"]["success_ci"] == [-100, 100]
    assert scores["x"]["new"]["delta_ci"] == [-1, 1]


def test_missing_pair_denominator() -> None:
    """无入参。三组共用同一种子，中间一组退出时仅由另两组决定连续量差值。"""
    from harness.noisy_mpc_score import compare

    rows = [
        _row("x", "a", 1, "success", 1.0),
        _row("x", "b", 1, "timeout", 2.0),
        _row("y", "a", 1, "failed"),
        _row("y", "b", 1, "success", 100.0),
        _row("z", "a", 1, "timeout", 5.0),
        _row("z", "b", 1, "success", 2.0),
    ]
    summary = compare(rows, ["a", "b"], ["x", "y", "z"], bootstrap=True)
    total = summary["all"]["b"]
    assert total["n"] == 3 and total["paired"] == 2
    assert total["delta_ci"] == [-1, -1]
    assert total["success_ci"] == pytest.approx([100 / 3, 100 / 3])


def test_unpaired_input() -> None:
    """无入参。拒绝缺失、重复、额外方法以及组间种子不一致的样本。"""
    from harness.noisy_mpc_score import compare

    a = _row("x", "m", 1, "success")
    b = _row("y", "m", 1, "failed")
    for invalid in ([], [a], [a, b, a], [a, b | {"seed": 2}], [a, b | {"method": "n"}]):
        with pytest.raises(ValueError):
            compare(invalid, ["m"], ["x", "y"])
    for methods, groups in [
        (["m", "m"], ["x", "y"]),
        (["m", "n"], ["x", "y"]),
        (["m"], ["x", "x"]),
        (["m"], ["all"]),
    ]:
        with pytest.raises(ValueError):
            compare([a, b], methods, groups)
