"""检验固定协方差设计、上拍施力、独立选参与复算边界。"""

import json
from pathlib import Path

import numpy as np
import pytest

from harness import kalman_cases as cases
from harness import kalman_study as study
from harness.estimation_cases import fixed_lqr
from harness.estimation_cases import plan as old_plan
from harness.kalman_design import model, select, theory
from robot_control_lab.cart_filters import noise_covariances
from robot_control_lab.kalman_noise import CartNoise, TunedKalman


def test_structured_covariance() -> None:
    """无入参。检查原方差、同一股水平力的反向耦合和标准差倍率的平方。"""
    b = model().B
    q, r = CartNoise().matrices(b)
    old_q, old_r = noise_covariances()
    np.testing.assert_array_equal(q, old_q)
    np.testing.assert_array_equal(r, old_r)
    qp, rp = CartNoise(force=0.2, angle_ratio=2.0, omega_ratio=0.5).matrices(b)
    np.testing.assert_allclose(qp - q, 0.04 * b @ b.T)
    assert qp[1, 3] < 0
    assert np.linalg.eigvalsh(qp)[0] > -1e-14
    np.testing.assert_allclose(rp.diagonal(), r.diagonal() * [1, 1, 4, 0.25])
    for kwargs in ({"force": -1.0}, {"angle_ratio": 0.0}, {"angular": np.nan}):
        with pytest.raises(ValueError):
            CartNoise(**kwargs)


def test_first_sample_and_reset() -> None:
    """无入参。首测不重复融合，重置取新 R；没有上拍实加力不能预测。"""
    config = CartNoise(angle_ratio=1.8, force=0.07)
    observer = TunedKalman(config)
    r = config.matrices(model().B)[1]
    value = (0.1, 0.1, -0.01, 0.0)
    with pytest.raises(ValueError):
        observer.update(value, (0.2,))
    assert observer.update(value) == value
    np.testing.assert_array_equal(observer.covariance, r)
    with pytest.raises(ValueError):
        observer.update(value)
    observer.update(value, (0.2,))
    assert not np.array_equal(observer.covariance, r)
    observer.reset()
    np.testing.assert_array_equal(observer.covariance, r)


def test_feedback_identity() -> None:
    """无入参。配置原协方差时，回放和带外扰、限幅的闭环均与原 KF 一致。"""
    sample = cases.plan("dev")[-1]
    policy = fixed_lqr()
    tape, rows = study.compare(sample, policy, {"copy": CartNoise()})
    assert tape["estimates"]["copy"] == tape["estimates"]["kf"]
    assert rows["copy"]["trace"] == rows["kf"]["trace"]
    assert any(step["saturated"] for step in rows["copy"]["trace"])
    assert any(step["pulse"] for step in rows["copy"]["trace"])
    assert np.all(theory(model(), policy, CartNoise()) > 0)


def test_new_cases() -> None:
    """无入参。仅检查预登记输入，开发、保留和上一批随机源与镜像初态分开。"""
    old = old_plan()
    new = cases.plan("dev")
    hold = cases.plan("holdout")
    assert (len(new), len(hold)) == (288, 768)
    assert all(s.trial.case.split == "test" for s in hold)
    for group, other in ((old, new), (old, hold), (new, hold)):
        assert {s.trial.case.seed for s in group}.isdisjoint(
            s.trial.case.seed for s in other
        )
        assert {s.trial.plant.initial for s in group}.isdisjoint(
            s.trial.plant.initial for s in other
        )
    for rows in (new, hold):
        pulses = [s.trial.case.pulse * 4 for s in rows if s.group == "pulse"]
        assert set(pulses) == {s * x for x in (1.8, 2.4, 3.0, 2.1) for s in (-1, 1)}
        for j in range(0, len(rows), 12):
            assert len({s.trial.plant.initial for s in rows[j : j + 6]}) == 1
            assert rows[j].trial.plant.initial == tuple(
                -x for x in rows[j + 6].trial.plant.initial
            )


def test_selection_guards() -> None:
    """无入参。超限和未恢复不可用高成功率掩盖，并列时保留原 KF。"""
    candidates = [f"q{i}" for i in range(9)]
    report: dict[str, dict] = {}
    for group in ("clean", "noise", "changed", "pulse", "all"):
        report[group] = {
            "replay": {
                n: {"theta_rad": 0.1, "omega_rad_s": 1.0} for n in ["kf", *candidates]
            },
            "closed": {
                n: {
                    "success": 4,
                    "success_rate": 0.5,
                    "n": 8,
                    "failure": 0,
                    "recovery_missing": 0,
                    "metrics": {"recovery_s": 1.0},
                    "points": {"total": 70.0},
                }
                for n in ["kf", *candidates]
            },
        }
    assert select(report, candidates)["selected"] == "kf"
    for name in candidates[:4]:
        report["noise"]["closed"][name]["success_rate"] = 1
    report["pulse"]["closed"]["q0"]["recovery_missing"] = 1
    report["noise"]["replay"]["q1"]["theta_rad"] = 0.106
    report["all"]["closed"]["q2"]["failure"] = 1
    result = select(report, candidates)
    assert result["selected"] == "q3"
    assert all(result["criteria"][key]["excluded"] for key in candidates[:3])


def test_holdout_blocks_before_sampling(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """用 tmp_path 临时目录与 monkeypatch 隔离预审记录，检查未授权时不生成回合。"""
    monkeypatch.setattr(study, "APPROVAL", tmp_path / "none")
    monkeypatch.setattr(study, "plan", lambda *_: pytest.fail("不应抽样"))
    monkeypatch.setattr(study, "design", lambda *_: pytest.fail("严禁评测中选参"))
    with pytest.raises(ValueError, match="预审"):
        study.run(tmp_path / "bad", holdout=True)
    assert not (tmp_path / "bad").exists()


def test_replay_integrity(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时路径 tmp_path 和 monkeypatch 缩至一个开发块，验证顺序和防覆盖。"""
    cfg = cases.settings()
    cfg["dev"]["pairs"] = 1
    cfg["bootstrap"]["draws"] = 30
    for module in (cases, study):
        monkeypatch.setattr(module, "settings", lambda: cfg)
    trial = {"noise": {"force": 0.02}}
    monkeypatch.setattr(study, "design", lambda _: {f"q{i}": trial for i in range(9)})
    root = tmp_path / "kf"
    result = study.run(root)
    assert result == study.run(root, verify=True)
    with pytest.raises(FileExistsError):
        study.run(root)
    (root / "episodes.jsonl").write_bytes(b"{}\n")
    checks = study.old._hashes(root)
    (root / "checksums.json").write_text(
        json.dumps(checks, sort_keys=True), encoding="utf8"
    )
    with pytest.raises(ValueError, match="逐拍复算"):
        study.run(root, verify=True)


def test_frozen_selection() -> None:
    """无入参。确认九套参数、选优排序与仓库中的控制器和评分版本一致。"""
    frozen = json.loads(cases.FREEZE.read_bytes())
    assert frozen["sources"] == study.inputs(fixed_lqr())
    names = [f"q{i}{j}" for i in range(1, 4) for j in range(1, 4)]
    assert set(frozen["parameters"]) == set(names)
    assert set(frozen["criteria"]) == {"kf", *names}
    criteria = frozen["criteria"]
    valid = [k for k in ["kf", *names] if not criteria[k]["excluded"]]
    assert frozen["selected"] == min(valid, key=lambda k: criteria[k]["loss"])
    for params in frozen["parameters"].values():
        q, r = CartNoise(**params).matrices(model().B)
        assert np.linalg.eigvalsh(q).min() >= -1e-12
        assert np.linalg.eigvalsh(r).min() > 0
