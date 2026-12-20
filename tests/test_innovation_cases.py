"""检查新息 KF 的工况分层与随机源隔离，只生成输入，不执行控制器。"""

import json
from collections import Counter
from itertools import product
from math import degrees
from pathlib import Path

import pytest

from harness import estimation_cases, innovation_cases, kalman_cases


@pytest.mark.parametrize(("split", "pairs"), [("dev", 24), ("holdout", 96)])
def test_mirror_blocks(split: str, pairs: int) -> None:
    """按分组名 split 和块数 pairs 核对初态分层、同源观测与脉冲镜像。"""
    rows = innovation_cases.plan(split)
    assert len(rows) == len({r.key for r in rows}) == 12 * pairs
    assert rows == innovation_cases.plan(split)
    assert len({r.trial.case.seed for r in rows}) == 2 * pairs
    levels = estimation_cases.registration()["groups"]
    for block in range(pairs):
        left = rows[block * 12 : block * 12 + 6]
        right = rows[block * 12 + 6 : block * 12 + 12]
        for side in (left, right):
            assert [s.group for s in side] == list(levels)
            assert [s.trial.case.noise for s in side] == list(levels.values())
            assert len({s.trial.case.seed for s in side}) == 1
            assert len({s.trial.plant.initial for s in side}) == 1
            assert [s.trial.case.group for s in side] == [
                "nominal",
                "noise",
                "noise",
                "noise",
                "parameters",
                "disturbance",
            ]
            for s in side:
                assert s.block == block
                assert s.trial.case.split == ("dev" if split == "dev" else "test")
                assert s.trial.case.scale == s.trial.plant.scale
                if s.group != "pulse":
                    assert s.trial.case.pulse == 0
                if s.group != "changed":
                    assert s.trial.plant.scale == s.trial.plant.length_scale == 1
        x, v, theta, omega = left[0].trial.plant.initial
        assert abs(x) <= 0.12 and max(abs(v), abs(omega)) <= 0.14
        assert block < pairs * (degrees(theta) - 3) / 11 < block + 1
        assert right[0].trial.plant.initial == (-x, -v, -theta, -omega)
        assert right[5].trial.case.pulse == -left[5].trial.case.pulse
        assert right[4].trial.plant.scale == left[4].trial.plant.scale
        assert right[4].trial.plant.length_scale == left[4].trial.plant.length_scale


def test_balanced_factors() -> None:
    """无入参。每八层正向初态包含四档双向脉冲，质量和长度完整交叉两次。"""
    pulses = Counter(sign * n for sign, n in product((-1, 1), (1.6, 2.0, 2.6, 3.2)))
    scales = Counter(list(product((0.88, 1.12), (0.90, 1.10))) * 2)
    for split in ("dev", "holdout"):
        rows = innovation_cases.plan(split)
        for begin in range(0, len(rows), 8 * 12):
            band = rows[begin : begin + 8 * 12]
            assert Counter(4 * s.trial.case.pulse for s in band[5::12]) == pulses
            assert (
                Counter(
                    (s.trial.plant.scale, s.trial.plant.length_scale)
                    for s in band[4::12]
                )
                == scales
            )


def test_disjoint_inputs() -> None:
    """无入参。开发组和保留组均不得复用前两版估计实验的初态与测量种子。"""
    previous = [
        *estimation_cases.plan(),
        *kalman_cases.plan("dev"),
        *kalman_cases.plan("holdout"),
    ]
    for split in ("dev", "holdout"):
        rows = innovation_cases.plan(split)
        assert {s.trial.plant.initial for s in previous}.isdisjoint(
            s.trial.plant.initial for s in rows
        )
        assert {s.trial.case.seed for s in previous}.isdisjoint(
            s.trial.case.seed for s in rows
        )
        previous.extend(rows)


def test_invalid_settings(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时目录 tmp_path 和 monkeypatch 替换登记路径，验证交叉和部分重叠。"""
    cfg = innovation_cases.settings()
    spec = tmp_path / "test.json"
    monkeypatch.setattr(innovation_cases, "SPEC", spec)
    dev = cfg["dev"]
    for changes in (
        {"initial": dev["sensor"] + 1},
        {"sensor": dev["sensor"] + 2 * dev["pairs"] - 1},
        {"initial": dev["initial"]},
        {"sensor": kalman_cases.settings()["holdout"]["sensor"] - 1},
        {"initial": estimation_cases.registration()["start_rng"]},
        {"pairs": 7},
    ):
        other = dict(cfg, holdout=cfg["holdout"] | changes)
        spec.write_text(json.dumps(other), encoding="utf8")
        with pytest.raises(ValueError):
            innovation_cases.settings()
    with pytest.raises(ValueError):
        innovation_cases.plan("test")
