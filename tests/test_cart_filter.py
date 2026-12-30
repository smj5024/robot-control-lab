"""校验滤波的时间顺序、扰动适应、旁路、冻结和配对分母。"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from harness.feedback_cases import NoiseCase

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")

ZERO = (0.0, 0.0, 0.0, 0.0)


def test_nominal_covariance() -> None:
    """无入参。用独立的线性卡尔曼更新核对零初态时第二拍的均值和协方差。"""
    from harness.benchmarks.cartpole import CONTROL_HZ, linear_model
    from robot_control_lab.cart_filter import SENSOR_SIGMA, CartKalman
    from robot_control_lab.linear import StateSpace

    a, b = linear_model()
    model = StateSpace(a, tuple((x,) for x in b)).discrete(1 / CONTROL_HZ)
    observer = CartKalman(force_std=0.04)
    z = (0.001, -0.004, 0.002, 0.005)
    assert observer.update(ZERO) == ZERO
    corrected = observer.update(z, (0.0,))
    r = np.diag(np.square(SENSOR_SIGMA))
    prior = model.A @ r @ model.A.T + 0.04**2 * model.B @ model.B.T
    gain = prior @ np.linalg.inv(prior + r)
    assert not observer.boost
    np.testing.assert_allclose(corrected, gain @ z, atol=1e-13)
    np.testing.assert_allclose(
        observer.covariance, (np.eye(4) - gain) @ prior, atol=1e-13
    )


def test_force_innovation() -> None:
    """无入参。仅外力方向有大新息时放宽过程误差，丢失回读后清空历史。"""
    from robot_control_lab.cart_filter import CartKalman
    from robot_control_lab.models.cartpole import CartPole

    strike = CartPole().advance(ZERO, (0.0,), 0.6)
    adaptive, fixed = CartKalman(), CartKalman(gate=None)
    for observer in (adaptive, fixed):
        assert observer.update(ZERO) == ZERO
    fast = adaptive.update(strike, (0.0,))
    slow = fixed.update(strike, (0.0,))
    assert adaptive.boost and not fixed.boost
    assert abs(fast[1] - strike[1]) < abs(slow[1] - strike[1])
    assert adaptive.update(strike, None) == strike
    assert not adaptive.boost
    adaptive.reset()
    assert adaptive.state is None
    assert adaptive.update(strike, (0.0,)) == strike


@pytest.mark.parametrize("method", ["lqr", "pid", "mpc"])
def test_feedback_timing(method: str) -> None:
    """传入控制器名 method，核对首拍因果关系、噪声旁路和重复回放，返回空。"""
    from harness.feedback_study import policies, simulate
    from robot_control_lab.cart_filter import CartKalman

    spec = policies()[method]
    exact = NoiseCase(11, 8, scale=0, motor=0.15)
    assert simulate(exact, spec, None) == simulate(exact, spec, CartKalman(0))
    observer = CartKalman()
    case = NoiseCase(11, 8, pulse=2.4)
    row, trace = simulate(case, spec, observer)
    assert (row, trace) == simulate(case, spec, observer)
    _, calm = simulate(NoiseCase(11, 8), spec, observer)
    # 第 30 拍仅动力学受外力，同拍控制量不能预知冲击。
    assert trace[:30] == calm[:30]
    assert trace[30][:14] == calm[30][:14]
    assert trace[30][14:] != calm[30][14:]
    assert trace[0][4:8] == trace[0][8:12]
    assert trace[0][:4] != trace[0][8:12]
    assert np.linalg.eigvalsh(observer.covariance).min() >= -1e-15
    assert row["estimate_rmse"][3] < row["measured_rmse"][3]


def test_frozen_inputs(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时路径 tmp_path 和替换器 monkeypatch 核对冻结文件及隔离，返回空。"""
    from harness import feedback_study as study
    from robot_control_lab.cart_filter import DEFAULT_FORCE_STD

    data = json.loads(study.LOCK.read_bytes())
    assert data == dict(files=study._inputs(), force_std=DEFAULT_FORCE_STD)
    dev = {case.seed for _, case in study.cases("dev")}
    check = {case.seed for _, case in study.cases("validation")}
    assert len(dev) == 12 and len(check) == 64
    assert dev.isdisjoint(check)
    assert (dev | check).isdisjoint(range(82461000, 82461064))
    with pytest.raises(ValueError, match="复验"):
        study.rank([dict(split="validation")])
    lock = tmp_path / "lock.json"
    lock.write_text(json.dumps(data | {"force_std": 1.0}), encoding="utf8")
    monkeypatch.setattr(study, "LOCK", lock)
    with pytest.raises(ValueError, match="冻结"):
        study.run(tmp_path / "output", True)
    assert not (tmp_path / "output").exists()


def test_invalid_feedback() -> None:
    """无入参。验证错误测量维度、非法回读和参数会被拒绝，无返回值。"""
    from robot_control_lab.cart_filter import CartKalman

    for config in ({"force_std": -1.0}, {"scale": float("nan")}, {"gate": 0.0}):
        with pytest.raises(ValueError):
            CartKalman(**config)
    with pytest.raises(ValueError):
        CartKalman().update((0.0, 1.0))
    with pytest.raises(ValueError):
        CartKalman().update(ZERO, (float("inf"),))
