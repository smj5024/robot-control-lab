"""检查大新息出现时单次测量的时序、后验协方差及配对复验分母。"""

from __future__ import annotations

from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")


def test_single_posterior() -> None:
    """无入参。遇到大冲击后，估计与从上拍独立做一次普通校正的结果相同。"""
    from robot_control_lab.cart_filter import CartKalman
    from robot_control_lab.impact_filter import ImpactKalman

    zero = (0.0,) * 4
    observer = ImpactKalman()
    observer.update(zero)
    for _ in range(4):
        observer.sample(zero)
    observer.update(zero, (0.0,))
    assert not observer.latest
    reference = CartKalman()
    reference.state = observer.state
    reference.covariance = observer.covariance.copy()
    # 四次中间读数和终点读数均来自同一方向的冲击，故末次速度偏差最大。
    for n in range(1, 5):
        observer.sample((0.0, 0.06 * n, 0.0, -0.12 * n))
    end = (0.01, 0.3, -0.02, -0.6)
    estimate = observer.update(end, (0.0,))
    assert observer.latest
    assert estimate == reference.update(end, (0.0,))
    np.testing.assert_array_equal(observer.covariance, reference.covariance)
    assert observer.boost == reference.boost
    observer.reset()
    assert not observer.latest and observer.state is None and not observer.pending


def test_impact_batch(tmp_path: Path) -> None:
    """输入临时目录 tmp_path，核对独立种子、同工况的测量误差及冲击时间窗口。"""
    import json

    from harness.feedback_study import SPLITS, cases
    from harness.impact_study import _batch, run, schedule

    plan = schedule()
    seeds = {c.seed for _, c in plan}
    assert len(plan) == 256 and len(seeds) == 64
    assert all(seeds.isdisjoint(c.seed for _, c in cases(s)) for s in SPLITS)
    with pytest.raises(ValueError):
        run(tmp_path, 0)
    batch = _batch(plan[2])
    assert len(batch) == 12
    errors = []
    for row, record in batch:
        assert row["group"] == "pulse"
        data = np.array(json.loads(record)["trace"])
        errors.append(data[:, 4:8] - data[:, :4])
        window = np.degrees(data[31:35, 11] - data[31:35, 3])
        assert row["impact_deg_s"] == pytest.approx(np.sqrt(np.mean(window**2)))
    for item in errors[1:]:
        np.testing.assert_allclose(item, errors[0], atol=1e-13)
