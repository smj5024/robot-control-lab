"""验证推力抖动实验的工况设计与随机源隔离，只生成输入，不执行控制器。"""

import json
from collections import Counter
from itertools import product
from math import degrees
from pathlib import Path

import pytest

from harness import estimation_cases, innovation_cases, jitter_cases, kalman_cases


@pytest.mark.parametrize(("split", "pairs"), [("dev", 32), ("holdout", 128)])
def test_jitter_plan(split: str, pairs: int) -> None:
    """用分组名 split 和镜像对数 pairs 检查配对、初态分层、噪声和物理量，返回空。"""
    rows = jitter_cases.plan(split)
    assert len(rows) == len({r.key for r in rows}) == 12 * pairs
    assert rows == jitter_cases.plan(split)
    assert len({r.trial.case.seed for r in rows}) == 2 * pairs
    levels = estimation_cases.registration()["groups"]
    for block in range(pairs):
        pos = rows[12 * block : 12 * block + 6]
        neg = rows[12 * block + 6 : 12 * block + 12]
        for side in (pos, neg):
            assert len({s.trial.plant.initial for s in side}) == 1
            assert len({s.trial.case.seed for s in side}) == 1
            assert [s.group for s in side] == list(levels)
            assert [s.trial.case.noise for s in side] == list(levels.values())
            assert [s.trial.case.group for s in side] == [
                "nominal",
                "noise",
                "noise",
                "noise",
                "parameters",
                "disturbance",
            ]
            for sample in side:
                assert sample.block == block
                case, plant = sample.trial.case, sample.trial.plant
                assert case.split == ("dev" if split == "dev" else "test")
                assert case.scale == plant.scale
                if sample.group != "pulse":
                    assert case.pulse == 0
                if sample.group != "changed":
                    assert plant.scale == plant.length_scale == 1
        x, v, theta, omega = pos[0].trial.plant.initial
        assert abs(x) <= 0.12 and max(abs(v), abs(omega)) <= 0.14
        assert block < pairs * (degrees(theta) - 3) / 11 < block + 1
        assert neg[0].trial.plant.initial == (-x, -v, -theta, -omega)
        assert neg[5].trial.case.pulse == -pos[5].trial.case.pulse
        assert neg[4].trial.plant.scale == pos[4].trial.plant.scale
        assert neg[4].trial.plant.length_scale == pos[4].trial.plant.length_scale

    # 每八对检查一次，防止只在全部样本中平衡，却把最强的外力集中在大倾角组。
    forces = Counter(n * s for n, s in product((1.2, 1.9, 2.5, 3.1), (1, -1)))
    scales = Counter(list(product((0.88, 1.12), (0.9, 1.1))) * 2)
    for begin in range(0, len(rows), 96):
        band = rows[begin : begin + 96]
        assert Counter(s.trial.case.pulse * 4 for s in band[5::12]) == forces
        changed = [s.trial.plant for s in band[4::12]]
        assert Counter((p.scale, p.length_scale) for p in changed) == scales


def test_new_starts_and_seeds() -> None:
    """无入参。对照旧版估计实验，验证未复用初态和测量种子，返回空。"""
    previous = list(estimation_cases.plan())
    for module in (kalman_cases, innovation_cases):
        for split in ("dev", "holdout"):
            previous.extend(module.plan(split))
    for split in ("dev", "holdout"):
        samples = jitter_cases.plan(split)
        assert {s.trial.case.seed for s in samples}.isdisjoint(
            s.trial.case.seed for s in previous
        )
        assert {s.trial.plant.initial for s in samples}.isdisjoint(
            s.trial.plant.initial for s in previous
        )
        previous.extend(samples)


def test_reject_reused_inputs(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用 tmp_path 目录与 monkeypatch 替换登记，检查能否拒绝重复种子和错误配置。"""
    cfg = jitter_cases.settings()
    dev = cfg["dev"]
    previous = innovation_cases.settings()
    spec = tmp_path / "cases.json"
    monkeypatch.setattr(jitter_cases, "SPEC", spec)
    for changes in (
        {"initial": dev["sensor"]},
        {"initial": dev["initial"]},
        {"sensor": dev["sensor"] + 2 * dev["pairs"] - 1},
        {"initial": previous["dev"]["initial"]},
        {"sensor": previous["holdout"]["sensor"] - 1},
        {"sensor": kalman_cases.settings()["dev"]["sensor"]},
        {"initial": estimation_cases.registration()["start_rng"]},
        {"initial": cfg["bootstrap"]["seed"]},
        {"initial": previous["bootstrap"]["seed"]},
        {"initial": cfg["holdout"]["sensor"] + 1},
        {"pairs": 96},
    ):
        bad = dict(cfg, holdout=cfg["holdout"] | changes)
        spec.write_text(json.dumps(bad), encoding="utf8")
        with pytest.raises(ValueError):
            jitter_cases.settings()
    for bad in (
        dict(cfg, bootstrap=cfg["bootstrap"] | {"draws": 2000}),
        dict(cfg, pulses_N=previous["pulses_N"]),
    ):
        spec.write_text(json.dumps(bad), encoding="utf8")
        with pytest.raises(ValueError):
            jitter_cases.settings()
    with pytest.raises(ValueError, match="未知工况集"):
        jitter_cases.plan("test")
