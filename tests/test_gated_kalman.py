"""检查受扰确认的因果性、实际方差、开发选优和独立复验隔离。"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from harness import gated_cases, gated_stats, gated_study, gated_trials, mpc_trials
from harness.phase_trials import metrics
from robot_control_lab.gated_kalman import GateConfig, GatedEstimate
from robot_control_lab.phase_kalman import PhaseConfig, PhaseEstimate


def test_quiet_identity() -> None:
    """无入参。静稳时即便有非零实加力，状态、协方差和模式也应逐拍等于 k11。"""
    base = mpc_trials.baseline()[1]
    control = PhaseEstimate(base, PhaseConfig(0.12))
    obs = GatedEstimate(base, GateConfig(8, 6))
    state = (0.0,) * 4
    for i in range(24):
        u = (0.25,) if i else None
        if i:
            state = tuple(obs.a @ state + obs.b * 0.25)
        assert control.update(state, u) == obs.update(state, u)
        assert control.probability == obs.probability
        assert obs.extra == 0 and not obs.confirmed
        np.testing.assert_array_equal(obs.covariance, control.covariance)
    assert obs.scale == 0.12


def test_direction_and_taper() -> None:
    """无入参。排除单次尖峰、反向和低概率，验证确认后限幅、退出不反弹及复位。"""
    obs = GatedEstimate(mpc_trials.baseline()[1], GateConfig(8, 6))
    for p, z in ((1, 4), (1, -5), (0.79, -4), (0.8, -6)):
        obs.probability, obs.z = p, z
        obs._prepare(0.5)
        assert not obs.confirmed and obs.extra == 0
    obs._prepare(2.0)
    assert obs.confirmed and obs.extra > 0
    assert obs._q[3, 3] == pytest.approx(9 * obs._nominal[3, 3], abs=1e-14)
    start = obs.extra
    obs.probability = 0
    values = []
    for i in range(1, 7):
        obs._prepare(float(i))
        values.append(obs.extra)
        assert np.linalg.eigvalsh(obs._q).min() >= -1e-15
    assert all(a > b for a, b in zip([start, *values[:-1]], values, strict=True))
    assert values[2] == pytest.approx(start / 2)
    assert values[-1] == 0
    obs.reset()
    assert obs.previous is None and not obs.confirmed and obs.extra == 0
    np.testing.assert_array_equal(obs._q, obs._nominal)
    for cap, fade in ((8, 7), (float("nan"), 0), (-1, 1), (9, 6)):
        with pytest.raises(ValueError):
            GateConfig(cap, fade)


def test_causal_trace() -> None:
    """无入参。按已记录的两拍新息复算所有确认信号，排除误用当前或未来测量。"""
    _, params, cfg = gated_study.inputs()
    samples = gated_cases.plan("dev")[:6]
    sample = next(s for s in samples if s.group == "pulse")
    for name in ("smooth", "hard"):
        record = gated_trials.run_one(sample, name, cfg, params[name])
        trace = record["trace"]
        assert len(trace) == 135
        assert any(r["extra"] > 0 for r in trace)
        for i, step in enumerate(trace):
            expected = False
            if i >= 2:
                a, b = trace[i - 2 : i]
                expected = min(a["p"], b["p"]) >= 0.8 and a["z"] * b["z"] > 0
            assert step["confirmed"] == expected
            if name == "hard" and not expected:
                assert step["extra"] == 0
        early = dict(record, trace=trace[:5])
        assert metrics(early)["failure"] and metrics(early)["post"] is None
        assert not metrics(early)["hold45"]


def test_scoring() -> None:
    """无入参。即使更多回合成功，抖动、恢复和任一噪声组的超限仍应阻止选用。"""
    base = dict(failed=0, clean=10, success=20, hold=2, recovered=8, post=1.0)
    for k in ("all", *gated_stats.NOISE):
        base[k] = [1.0, 1.0, 1.0]
    better = dict(base, hold=3, success=21)
    data = dict(a12=base, hard=base, smooth=base, unit=better)
    assert gated_stats.decide(data)["selected"] == "unit"
    for change, key in (
        (dict(noise15=[1, 1.0026, 1]), "noise15/omega"),
        (dict(noise20=[1, 1, 1.0001]), "noise20/jitter"),
        (dict(recovered=7), "recovered"),
        (dict(post=None), "post"),
        (dict(post=1.001), "post"),
        (dict(failed=1), "failure"),
    ):
        data["unit"] = dict(better, **change)
        result = gated_stats.decide(data)
        assert result["diagnostic"] and result["selected"] == "smooth"
        assert result["failed"]["unit"] == [key]


def test_split_and_freeze(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时目录 tmp_path 和替换器 monkeypatch 验证重复种子与篡改结论被拒绝。"""
    cfg = gated_cases.settings()
    cfg["dev"]["sensor"] = cfg["validation"]["sensor"]
    path = tmp_path / "cases.json"
    path.write_text(json.dumps(cfg), encoding="utf8")
    with monkeypatch.context() as m:
        m.setattr(gated_cases, "SPEC", path)
        with pytest.raises(ValueError):
            gated_cases.settings()
    files, params, _ = gated_study.inputs()
    locked = gated_study.locked(files, params)
    assert list(locked)[:2] == ["a12", "k31"] and len(locked) == 3
    info = json.loads(gated_study.FREEZE.read_bytes())
    info["diagnostic"] = not info["diagnostic"]
    path.write_text(json.dumps(info), encoding="utf8")
    monkeypatch.setattr(gated_study, "FREEZE", path)
    with pytest.raises(ValueError):
        gated_study.locked(files, params)
    with pytest.raises(ValueError):
        gated_study.run(
            tmp_path, split="validation", workers=1, verify=False, freeze=True
        )


def test_manifest_audit(tmp_path: Path) -> None:
    """在临时目录 tmp_path 模拟来源被替换，重新生成文件摘要也应拒绝审计。"""
    from robot_control_lab import study

    for name in study.RECORDS:
        (tmp_path / name).write_text("{}", encoding="utf8")
    checksums = study.encode(study._hashes(tmp_path))
    (tmp_path / "checksums.json").write_text(checksums, encoding="utf8")
    with pytest.raises(ValueError, match="manifest.json"):
        gated_study.run(tmp_path, split="dev", workers=1, verify=True, audit=True)


def test_early_failure() -> None:
    """无入参。模拟撤力前物理失败，保留分母和失败，报告缺测并排除候选。"""
    _, _, cfg = gated_study.inputs()
    samples = gated_cases.plan("dev")[:12]
    rows = []
    for sample in samples:
        record = gated_trials.run_one(sample, "a12", cfg, {})
        if sample.group == "pulse":
            record["trace"] = record["trace"][:5]
            record["trace"][-1]["failed"] = True
        rows.append(gated_stats.score(record, record["trace"]))
    groups = [s.group for s in samples]
    item = gated_stats.report(rows, rows, groups, dict(pairs=1))
    assert item["all"]["n"] == 12 and item["all"]["failure"] == 2
    assert item["groups"]["pulse"]["post"] is None and not item["effects"]
    data = gated_stats.evidence(item)
    assert "failure" in gated_stats.reasons(data, data)
