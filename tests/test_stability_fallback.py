"""验证速度保护冲突的两种因果处理和原闭环对照。"""

from __future__ import annotations

import json

import numpy as np
import pytest

from harness import brake_cases, mpc_cases, recovery_cases, stability_cases
from harness import stability_fallback as study
from harness.innovation_cases import _seeds
from harness.stability_study import inputs
from robot_control_lab.cart_mpc import AppliedEstimate, MovePlan, MPCConfig


@pytest.mark.parametrize("side", [-1, 1])
def test_bounds(side: int) -> None:
    """方向 side 为 ±1，核对对称限幅、可行保护及不可行时原令不变。"""
    cfg = MPCConfig(**inputs()[1]["m33"])
    # 无力速度 0.075，增益 0.1，只能降至 0.045，夹在软目标与稳定带之间。
    assert study.correction(0, 0, 0, side * 0.075, 0.1, cfg, False) == pytest.approx(
        -side * 0.25
    )
    assert study.correction(0, 0, 0, side * 0.075, 0.1, cfg, True) == pytest.approx(
        -side * 0.30
    )
    for edge in (True, False):
        assert study.correction(0.01, 0, 0, side * 0.09, 0.1, cfg, edge) == 0.01
        assert study.correction(0.01, 0, 0, side * 0.02, 0.1, cfg, edge) == 0.01


def test_projection() -> None:
    """无入参。按实际三拍代价验证第一拍投影与重新求解结果一致。"""
    policy, a12 = study.baseline()
    obs = AppliedEstimate(a12)
    cfg = MPCConfig(**inputs()[1]["m33"])
    rng = np.random.default_rng(101)
    lower = np.array([-0.3, -cfg.limit, -cfg.limit])
    upper = -lower
    for slew in (cfg.slew, cfg.noisy):
        plan = MovePlan(obs, policy, cfg, slew)
        for _ in range(24):
            state = rng.uniform(-0.04, 0.04, 5)
            u = plan.solve(state, lower, upper)[0]
            narrow = upper.copy()
            narrow[0] = -0.25
            assert plan.solve(state, lower, narrow)[0] == pytest.approx(min(u, -0.25))


def test_dev_only() -> None:
    """无入参。核对六组配对、分叉复现和未介入时原命令一致。"""
    cfg = json.loads(study.SPEC.read_bytes())
    samples = study.plan(cfg)
    assert len(samples) == 1152 and all(s.trial.case.split == "dev" for s in samples)
    assert len({s.key for s in samples}) == len(samples)
    params = inputs()[1]
    r = study.compare(samples[0], params=params)
    for row in r[2:]:
        assert not row["changes"]
        assert [s["applied"] for s in row["trace"]] == [
            s["applied"] for s in r[1]["trace"]
        ]
    for row in study.compare(samples[5], params=params):
        assert len(row["extra"]) == 45
        assert row["max_planned"] <= 0.9 + 1e-10
    cfg["dev"]["sensor"] = 9750100
    with pytest.raises(ValueError):
        study.plan(cfg)


def test_disjoint_seeds() -> None:
    """无入参。逐批比对冲突试验与过往开发、复验、正式组的全部随机源。"""
    spec = json.loads(study.SPEC.read_bytes())["dev"]
    current = _seeds(spec) | {spec["bootstrap"]}
    assert len(current) == 2 * spec["pairs"] + 2
    previous = [stability_cases.settings()["dev"]]
    for source in (mpc_cases, recovery_cases, brake_cases):
        cfg = source.settings()
        previous.extend(cfg[name] for name in source.COUNTS)
    for batch in previous:
        assert current.isdisjoint(_seeds(batch) | {batch["bootstrap"]})
