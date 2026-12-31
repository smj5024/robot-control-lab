"""检查带噪 MPC 的数据隔离、选参条件和控制器间的公平比较。"""

import json
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")


def test_cohorts() -> None:
    """无入参。检查组间共用种子，开发和复验没有交叉，缺失或混入数据不能选参。"""
    from harness.noisy_mpc_cases import GROUPS, schedule
    from harness.noisy_mpc_study import CANDIDATES, select

    dev, validation = schedule("dev"), schedule("validation")
    seeds = {case.seed for _, case in dev}
    fresh = {case.seed for _, case in validation}
    assert len(seeds) == 40 and len(fresh) == 192 and seeds.isdisjoint(fresh)
    for cases, expected in ((dev, seeds), (validation, fresh)):
        assert len(cases) == len(GROUPS) * len(expected)
        for group in GROUPS:
            assert {case.seed for g, case in cases if group == g} == expected

    rows = [
        dict(method=name, seed=case.seed, group=group, split="dev")
        for name in ("mpc", *CANDIDATES)
        for group, case in dev
    ]
    for invalid in (rows[:-1], rows + [rows[0]], [rows[0]] + rows[:-1]):
        with pytest.raises(ValueError, match="开发批次"):
            select(invalid)
    rows[1]["split"] = "validation"
    with pytest.raises(ValueError, match="开发批次"):
        select(rows)


def test_lock(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """输入临时目录 tmp_path 与替换器 monkeypatch，核对改动冻结项后复验不启动。"""
    from harness import noisy_mpc_study as study

    files = study.sources()
    assert study.frozen(files) == {"trade": "local"}
    with pytest.raises(ValueError, match="冻结"):
        study.frozen(dict(files, extra="changed"))
    data = json.loads(study.LOCK.read_bytes())
    data["choices"]["trade"] = "early"
    changed = tmp_path / "changed.json"
    changed.write_text(json.dumps(data), encoding="utf8")
    monkeypatch.setattr(study, "LOCK", changed)
    out = tmp_path / "should-not-exist"
    with pytest.raises(ValueError, match="冻结"):
        study.run(out, validation=True)
    assert not out.exists()


def test_thresholds() -> None:
    """无入参。用构造数据隔离三项力差、恢复数和成功数，失败不许缩小分母。"""
    from harness.noisy_mpc_cases import GROUPS
    from harness.noisy_mpc_score import METRICS
    from harness.noisy_mpc_study import _pair

    rows = [
        dict(
            dict.fromkeys(METRICS, 1.0),
            method=method,
            group=group,
            seed=2,
            status="success" if method == "local" else "timeout",
            recovery_s=0.6 if group == "pulse" else None,
            exceeded=[False] * 4,
        )
        for group in GROUPS
        for method in ("mpc", "local")
    ]
    assert _pair(rows, "local", False)["strict"]
    local = {r["group"]: r for r in rows if r["method"] == "local"}
    local["both"]["delta_n"] = 1.04
    result = _pair(rows, "local", False)
    assert result["improved"] and result["trade"] and not result["strict"]
    local["both"]["delta_n"] = 1.06
    assert not _pair(rows, "local", False)["trade"]
    local["both"]["delta_n"] = 1.0
    local["motor"]["whole_n"] = 1.4
    assert not _pair(rows, "local", False)["trade"]
    local["motor"]["whole_n"] = 1.0
    local["pulse"]["recovery_s"] = None
    assert not _pair(rows, "local", False)["safe"]
    local["pulse"]["recovery_s"] = 0.6
    local["both"]["status"] = "failed"
    failed = _pair(rows, "local", False)
    assert not failed["trade"] and not failed["improved"] and not failed["safe"]
    assert failed["changes"][0] is None
    assert failed["stats"]["all"]["local"]["n"] == len(GROUPS)


def test_shared_noise() -> None:
    """无入参。手写小角度工况，比较四种方法逐拍传感器误差及电机误差。"""
    from harness.feedback_cases import NoiseCase
    from harness.noisy_mpc_runs import _batch

    names = ("mpc", "local", "pid", "lqr")
    job = ("both", NoiseCase(77, 5.0), names)
    batch = _batch(job)
    assert batch == _batch(job)
    assert tuple(row["method"] for row, _ in batch) == names
    samples = []
    for row, trace in batch:
        data = np.asarray(json.loads(trace))
        assert data.shape == (90, 18) and row["status"] in ("success", "timeout")
        samples.append(np.c_[data[:, 4:8] - data[:, :4], data[:, 13] - data[:, 12]])
    for sample in samples[1:]:
        np.testing.assert_allclose(sample, samples[0], atol=1e-12)
