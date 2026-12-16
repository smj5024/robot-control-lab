"""独立核对倒立摆的工况隔离、设计参数、冻结规则与逐拍复算。"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from harness import servo_study as lab
from harness.servo_cases import plan
from harness.servo_design import closed, design
from harness.servo_tune import build, load, rank, select
from robot_control_lab.cases import GROUPS
from robot_control_lab.models.cartpole import CartPole
from robot_control_lab.precision_study import cases
from robot_control_lab.study import encode


def test_cases_are_new() -> None:
    """只检查配置，开发、保留、历史工况随机源不相交，且初态非整数角。"""
    old = {case.seed for flag in (False, True) for case, _ in cases(flag)}
    dev, test = plan(), plan(True)
    assert len(dev) == 64 and len(test) == 96
    assert {x.case.seed for x in dev}.isdisjoint(x.case.seed for x in test)
    assert {x.plant.initial for x in dev}.isdisjoint(x.plant.initial for x in test)
    for trials in (dev, test):
        assert len({x.case.seed for x in trials}) == len(trials)
        assert old.isdisjoint(x.case.seed for x in trials)
        for item in trials:
            c = item.case
            assert c.split == ("dev" if trials is dev else "test")
            assert (c.noise > 0) == (c.group == "noise")
            assert (c.pulse != 0) == (c.group == "disturbance")
            assert (c.scale != 1) == (c.group == "parameters")
            assert (item.plant.length_scale != 1) == (c.group == "parameters")
            assert not float(np.degrees(item.plant.initial[2])).is_integer()
        for j in range(0, len(trials), 8):
            block = trials[j : j + 8]
            assert [x.case.group for x in block] == list(GROUPS) * 2
            assert all(x.plant.initial == block[0].plant.initial for x in block[:4])
            assert all(
                x.plant.initial == tuple(-v for v in block[0].plant.initial)
                for x in block[4:]
            )


def test_freeze_and_limits() -> None:
    """核对全部开发记录的选优、设计预算与矩阵归一化。"""
    data = load()
    assert len(data["records"]) == 20
    assert len(lab.roster(data["selected"])) == 18
    for r in data["records"]:
        d = r["design"]
        assert len(r["episodes"]) == 64
        assert sum(x[1] == "success" for x in r["episodes"]) == r["all"]["success"]
        assert np.mean([x[-1] for x in r["episodes"]]) == pytest.approx(rank(r)[1])
        if d["index"] == -1:
            continue
        assert d["converged"] and d["loss_history"][-1] <= d["loss_history"][0]
        assert 0 < d["radius"] < 1
        controller = build(d)
        controller.reset()
        zero = (0.0, 0.0)
        for i, axis in enumerate(np.eye(4)):
            controller.reset()
            actual = controller.act(tuple(axis * 1e-6), zero)[0] / 1e-6
            assert actual == pytest.approx(d["force_row"][i], abs=1e-6)
        if d["method"] == "lqr":
            assert sum(v for k, v in d["params"].items() if k.startswith("q_")) == (
                pytest.approx(4.0)
            )
    with pytest.raises(ValueError, match="候选"):
        select(data["records"][:-1])
    data["records"][0]["episodes"].pop()
    with pytest.raises(ValueError, match="配对"):
        select(data["records"])


def test_priority_and_budget() -> None:
    """异常更少优先，再看分数，拒绝超过九个候选的请求。"""

    def key(failed: int, score: float, wins: int) -> tuple[int, float, int]:
        """用失败数、均分、成功数构造排序键。"""
        return rank(
            {"all": {"failure": failed, "points": {"total": score}, "success": wins}}
        )

    assert key(0, 70, 50) > key(1, 90, 60)
    assert key(0, 72, 50) > key(0, 70, 51)
    for i in (-1, 9):
        with pytest.raises(ValueError):
            design("lqr", i)


def test_pid_augmented() -> None:
    """对照 PID 先积分再施力的两拍响应，验证增广矩阵与符号。"""
    item = load()["selected"]["pid"]
    params = item["params"]
    keys = ("position_kp", "position_ki", "position_kd", "angle_kp", "angle_kd")
    matrix, force = closed("pid", np.array([params[k] for k in keys]))
    state = np.array([0.01, 0, 0, 0, 0])
    controller = build(item)
    for _ in range(3):
        actual = controller.act(tuple(state[:4]), (0.0, 0.0))
        assert actual[0] == pytest.approx(force @ state)
        truth = CartPole().advance(tuple(state[:4]), actual, 0)
        state = matrix @ state
        assert state[:4] == pytest.approx(truth, abs=1e-7)


def test_review_gate(monkeypatch: pytest.MonkeyPatch) -> None:
    """注入 Git 只读结果，确保预审缺失、冒名和改分无法通过。"""
    review = {
        "passed": True,
        "by": "Antigravity",
        "commit": "a" * 40,
        "summary": "复核",
    }
    for bad in ({}, review | {"by": "Codex"}, review | {"passed": False}):
        with pytest.raises(ValueError, match="预审"):
            lab.authorize(bad, {})
    monkeypatch.setattr(lab.subprocess, "run", lambda *a, **k: None)
    monkeypatch.setattr(lab.subprocess, "check_output", lambda *a, **k: b"changed")
    with pytest.raises(ValueError, match="变动"):
        lab.authorize(review, lab.frozen())


def test_replay(tmp_path: Path) -> None:
    """在 tmp_path 临时目录复验开发轨迹，拒绝计分篡改与缺失行。"""
    trial = plan()[0]
    pool = {"pid": build(load()["selected"]["pid"])}
    path = tmp_path / "sample.jsonl"
    rows = lab.collect(path, lab.episodes((trial,), pool), False)
    assert rows == lab.collect(path, lab.episodes((trial,), pool), True)
    record = json.loads(path.read_bytes())
    record["points"]["total"] += 0.1
    path.write_text(encode(record), encoding="utf8")
    with pytest.raises(ValueError, match="复算"):
        lab.collect(path, lab.episodes((trial,), pool), True)
    path.write_bytes(b"")
    with pytest.raises(ValueError):
        lab.collect(path, lab.episodes((trial,), pool), True)
