"""用少量手写工况核对局部调权的预测、切换和实加力回读。"""

from __future__ import annotations

from dataclasses import replace

import pytest

from harness.feedback_cases import NoiseCase, noise_sample

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")


def test_forecast_and_switch() -> None:
    """无入参。按离散方程逐拍计算车位、车速，检查三种权重的切换。"""
    from harness.noisy_mpc_schedule import make_schedule
    from robot_control_lab.cart_filter import _model

    profile = make_schedule(NoiseCase(42, 5), "guard")
    a, b = _model()
    # 分别激励四个状态和上拍力，独立积分核对预测矩阵的所有列。
    for z in np.eye(5):
        x = z[:4]
        expected = []
        for step, force in enumerate(profile.nominal.prediction.free @ z, 1):
            x = a @ x + b * force
            expected.append(x[0] / 0.025)
            if 2 <= step <= 6:
                expected.append(x[1] / 0.05)
        np.testing.assert_allclose(profile.forecast @ z, expected, atol=1e-10)

    upright = (0.0,) * 4
    assert profile.choose(upright, 0.0) is profile.calm
    for sign in (1, -1):
        assert profile.choose((sign * 0.04, 0, 0, 0), 0) is profile.urgent
        assert profile.choose((sign * 0.07, 0, 0, 0), 0) is profile.nominal
        assert profile.choose(upright, sign * 1.21) is profile.nominal


@pytest.mark.parametrize(
    "case",
    [
        NoiseCase(42, 6, pulse=2.0),
        NoiseCase(43, -5, scale=0),
        NoiseCase(44, 60, limit=1),
    ],
)
def test_identical_weights(case: NoiseCase) -> None:
    """输入手写工况 case。三个阶段共用原 MPC 时，轨迹和计分应逐项相同。"""
    from harness.feedback_study import simulate
    from harness.noisy_mpc_cases import baselines
    from harness.noisy_mpc_schedule import make_schedule, run_schedule
    from robot_control_lab.impact_filter import ImpactKalman

    profile = make_schedule(case, "guard")
    fixed = replace(profile, calm=profile.nominal, urgent=profile.nominal)
    expected = simulate(case, baselines()["mpc"], ImpactKalman(case.scale))
    row, trace = run_schedule(case, fixed)
    assert (row, trace) == expected
    if case.limit == 1:
        assert row["status"] == "failed" and 0 < len(trace) < 90
    else:
        assert len(trace) == 90
    if case.pulse:
        assert row["recovery_s"] is not None
    if case.scale == 0:
        assert all(r[:4] == r[4:8] == r[8:12] for r in trace)


def test_hardware_feedback() -> None:
    """无入参。切换时按上拍实加力复算首个请求，独立核对噪声及两种硬件限制。"""
    from harness.noisy_mpc_schedule import make_schedule, run_schedule

    case = NoiseCase(45, 5, limit=4, slew=2)
    profile = make_schedule(case, "guard")
    row, trace = run_schedule(case, profile)
    assert len(trace) == 90 and row["status"] in ("success", "timeout")
    previous = 0.0
    used = set()
    for i, sample in enumerate(trace):
        obs = tuple(sample[8:12])
        requested, applied = sample[12:14]
        solver = profile.choose(obs, previous)
        used.add(solver)
        solver.applied(previous)
        assert requested == pytest.approx(solver.solve(obs)[0], abs=1e-8)
        assert abs(requested) <= case.limit + 1e-7
        assert abs(requested - previous) <= case.slew + 1e-7
        # 电机误差先叠加再限幅、限差。下一拍应使用此值，不能沿用请求力。
        noisy = requested + case.motor * noise_sample(case.seed, i)[4]
        low = max(-case.limit, previous - case.slew)
        high = min(case.limit, previous + case.slew)
        assert applied == pytest.approx(min(high, max(low, noisy)))
        previous = applied
    assert used == {profile.nominal, profile.calm, profile.urgent}
