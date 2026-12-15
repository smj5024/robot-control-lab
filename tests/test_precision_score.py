"""用模拟的配对回合检验倒立摆验收判定，不启动任何仿真。"""

import pytest

from robot_control_lab.precision_score import assess

LEARNED = ("ppo-11", "ppo-22", "ppo-33", "sac-11", "sac-22", "sac-33")
OUTCOMES = {
    "s": ("success", "stable_at_horizon"),
    "t": ("timeout", "step_limit"),
    "b": ("failure", "out_of_bounds"),
    "e": ("failure", "policy_action_error: ValueError"),
}


def _metrics(value: float) -> dict[str, float]:
    """由样本值 value 构造五种不同的模拟指标，便于区分均值。"""
    return {
        "rmse": value / 100,
        "position_rmse_m": value / 10,
        "effort": value,
        "slew_rms": value * 2,
        "inference_us": value * 3,
    }


def _rows(**changes: str) -> list[dict]:
    """按策略名与六个结局字符 changes 生成小样本，返回配对回合列表。"""
    # s 成功，t 超时，b 越界，e 策略异常。共同成功只有前两个工况。
    results = dict.fromkeys(LEARNED, "sstssb")
    results.update(pid="sssttb", lqr="sstttb", scheduled="tttttt")
    results.update(changes)
    rows = []
    for name, outcomes in results.items():
        for i, code in enumerate(outcomes):
            status, reason = OUTCOMES[code]
            value = (1, 5, 20, 40, 60, 80)[i]
            rows.append(
                {
                    "controller_id": name,
                    "seed": 23000 + i,
                    "scenario": "nominal",
                    "initial_state": (0.0, 0.0, 0.01 * (i + 1), 0.0),
                    "status": status,
                    "reason": reason,
                    "metrics": _metrics(value if name in LEARNED else 2 * value),
                }
            )
    return rows


def test_paired_means() -> None:
    """核对六个种子与两个基线的全部比较，均值只用双方共同成功样本。"""
    rows = _rows()
    result = assess(rows)
    assert result["all_passed"]
    assert len(result["pairs"]) == 12
    assert {(p["controller"], p["baseline"]) for p in result["pairs"]} == {
        (name, base) for name in LEARNED for base in ("pid", "lqr")
    }
    for pair in result["pairs"]:
        assert pair["passed"]
        assert pair["both"] == 2
        assert pair["only_controller"] == 2
        assert pair["only_baseline"] == (1 if pair["baseline"] == "pid" else 0)
        assert pair["neither"] == (1 if pair["baseline"] == "pid" else 2)
        means = pair["common_means"]
        assert means["controller"] == pytest.approx(_metrics(3))
        assert means["baseline"] == pytest.approx(_metrics(6))


@pytest.mark.parametrize("name", LEARNED)
def test_one_tie_blocks_all(name: str) -> None:
    """仅让策略名 name 对应的一个种子追平 PID，其他十一项通过也不能合格。"""
    result = assess(_rows(**{name: "sttssb"}))
    assert not result["all_passed"]
    failed = [
        (p["controller"], p["baseline"]) for p in result["pairs"] if not p["passed"]
    ]
    assert failed == [(name, "pid")]


@pytest.mark.parametrize(
    ("pid", "candidate"),
    [
        ("sssttb", "stttsb"),  # 成功数下降
        ("sssttt", "sstssb"),  # 新增一次失败和越界
        ("ssstte", "sstssb"),  # 失败总数相同，越界次数增加
        ("sssttb", "sstsse"),  # 失败总数相同，策略异常也要否决
        ("sssttb", "sesssb"),  # 成功数更高，越界相同，异常使失败总数增加
    ],
)
def test_rejected_pairs(pid: str, candidate: str) -> None:
    """以基线 pid 和候选 candidate 的结局字符串检验三项门槛与异常处理。"""
    result = assess(_rows(pid=pid, **{"sac-33": candidate}))
    assert not result["all_passed"]
    pair = next(
        p
        for p in result["pairs"]
        if p["controller"] == "sac-33" and p["baseline"] == "pid"
    )
    assert not pair["passed"]


def test_no_shared_success() -> None:
    """双方没有共同成功时保留配对结果，均值为空，不能伪造零误差。"""
    result = assess(_rows(pid="ttsttb"))
    assert result["all_passed"]
    for pair in result["pairs"]:
        if pair["baseline"] == "pid":
            assert pair["both"] == 0
            assert pair["common_means"] == {"controller": {}, "baseline": {}}


@pytest.mark.parametrize(
    "change", ["duplicate", "missing", "seed", "scenario", "initial_state"]
)
def test_reject_unpaired_rows(change: str) -> None:
    """用 change 指定重复、缺失、种子、工况或初态错配，均须拒绝。"""
    rows = _rows()
    if change == "duplicate":
        rows.append(rows[0].copy())
    elif change == "missing":
        rows.pop(0)
    else:
        rows[0][change] = {
            "seed": 23999,
            "scenario": "noise",
            "initial_state": (0.0, 0.0, -0.1, 0.0),
        }[change]
    with pytest.raises(ValueError):
        assess(rows)


@pytest.mark.parametrize("missing", ["pid", "lqr", "ppo-11", "sac-33"])
def test_missing_controller(missing: str) -> None:
    """按名称 missing 删除整组结果，禁止只用剩余控制器作判定。"""
    with pytest.raises(ValueError):
        assess([r for r in _rows() if r["controller_id"] != missing])
