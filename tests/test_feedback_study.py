"""检验新增高频对照的样本划分、测量丢失及困难约束的处理。"""

from __future__ import annotations

from pathlib import Path

import pytest

from harness.feedback_cases import NoiseCase

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")


def test_fresh_seeds(tmp_path: Path) -> None:
    """传入临时目录 tmp_path，检查新旧工况独立且本次复验无法用于选参。"""
    from harness.feedback_study import GROUPS, cases, rank, run

    batch = cases("dense")
    seeds = {case.seed for _, case in batch}
    assert len(batch) == 256 and len(seeds) == 64
    for group in GROUPS:
        assert {case.seed for g, case in batch if g == group} == seeds
    for split in ("dev", "validation"):
        assert seeds.isdisjoint(c.seed for _, c in cases(split))
    assert seeds.isdisjoint(range(82461000, 82461064))
    with pytest.raises(ValueError, match="复验"):
        rank([dict(split="dense")])
    with pytest.raises(ValueError):
        run(tmp_path / "mixed", True, dense=True)
    assert not (tmp_path / "mixed").exists()


def test_drop_samples() -> None:
    """无入参。缺少中间采样时只信当前测量且不套用五次平均方差，检查重复读数。"""
    from robot_control_lab.cart_filter import SENSOR_SIGMA
    from robot_control_lab.dense_filter import DenseKalman

    observer = DenseKalman()
    zero = (0.0,) * 4
    assert observer.update(zero) == zero
    variance = np.diag(np.square(SENSOR_SIGMA))
    np.testing.assert_allclose(observer.covariance, variance)
    observer.sample(zero)
    now = (0.02, 0.0, 0.0, 0.0)
    assert observer.update(now, (0.0,)) == now
    assert not observer.pending
    np.testing.assert_allclose(observer.covariance, variance)
    for _ in range(4):
        observer.sample(zero)
    with pytest.raises(ValueError):
        observer.sample(zero)
    observer.reset()
    assert observer.state is None and not observer.pending


def test_near_zero() -> None:
    """无入参。极小测量误差下保留实测噪声，两种估计都直通，避免奇异矩阵。"""
    from harness.feedback_study import policies, simulate, simulate_fast
    from robot_control_lab.cart_filter import CartKalman

    case = NoiseCase(6, 12, scale=1e-12, pulse=-2.4)
    spec = policies()["lqr"]
    raw = simulate(case, spec, None)
    assert raw[1][0][4:8] != raw[1][0][:4]
    assert simulate(case, spec, CartKalman(case.scale)) == raw
    assert simulate_fast(case, spec) == raw


def test_mpc_rail_failure() -> None:
    """无入参。困难力差下越轨仍须算作物理失败，不能提前报求解错误或忽略约束。"""
    from harness.feedback_study import policies, simulate_fast

    case = NoiseCase(31, 12, slew=1)
    row, trace = simulate_fast(case, policies()["mpc"])
    assert row["status"] == "failed" and len(trace) == 36
    assert abs(trace[-1][14]) > 2.4
    requests = np.asarray(trace)[:, 12]
    previous = np.asarray([0.0] + [step[13] for step in trace[:-1]])
    assert np.max(np.abs(requests - previous)) <= 1 + 1e-7
    assert np.max(np.abs(requests)) <= 10 + 1e-7


def test_scaled_retry(monkeypatch: pytest.MonkeyPatch) -> None:
    """用 monkeypatch 模拟一次退化，校验换算后整段力序列与原问题的解相同。"""
    from harness.clean_trials import controller
    from harness.feedback_study import _request, policies
    from robot_control_lab.mpc import LinearMPC

    policy = controller(NoiseCase(7, 9, slew=1).clean(), policies()["mpc"])
    assert isinstance(policy, LinearMPC)
    obs = (0.1, -0.15, 0.08, 0.03)
    policy.applied(0.55)
    original = policy.solve(obs)

    def fail_once(state: tuple, target: tuple) -> tuple:
        """接收四状态 state 和两项目标 target，抛出数值错误，无返回值。"""
        raise ArithmeticError("模拟退化")

    monkeypatch.setattr(policy, "act", fail_once)
    _request(policy, obs, (0.0, 0.0))
    np.testing.assert_allclose(policy.plan, original, atol=1e-8)
    with pytest.raises(ArithmeticError):
        _request(policy, obs, (0.1, 0.0))
