"""简化轮足模型的动力学、线性化和反馈方向回归检查。"""

import json
from collections import Counter
from math import cos, sin
from pathlib import Path

import pytest

from robot_control_lab import wheel_leg
from robot_control_lab.balance import load_balance
from robot_control_lab.models.cartpole import CartPole
from robot_control_lab.simulation import Simulator
from robot_control_lab.wheel_leg import WheelLeg, cases, controller, linear_model

ZERO = (0.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize("scale", [1.0, 1.12])
def test_power_balance(scale: float) -> None:
    """在质量与惯量倍率 scale 下，独立核对水平动量变化和机械功率。"""
    plant = WheelLeg(scale=scale)
    v, angle, omega = -0.7, 0.23, 1.4
    torque, force = 0.17, -0.3
    dx, ax, da, alpha = plant.derivative((0.1, v, angle, omega), torque, force)
    assert (dx, da) == (v, omega)

    # 两个均匀圆盘滚动，折算到轮轴的平移质量还需计入转动惯量。
    mass = 0.85 * scale
    total = mass + 1.5 * 0.25
    arm = mass * 0.23
    moment = 0.012 * scale + mass * 0.23**2
    coupling = arm * cos(angle)
    traction = torque / 0.06 + force - 0.05 * v
    momentum_rate = total * ax + coupling * alpha - arm * sin(angle) * omega**2
    assert momentum_rate == pytest.approx(traction)

    # 电机对机身施加反向力矩，输入功率包含 -τ·ω。
    energy_rate = (
        (total * v + coupling * omega) * ax
        + (moment * omega + coupling * v) * alpha
        - arm * sin(angle) * (v * omega + 9.8) * omega
    )
    assert energy_rate == pytest.approx(traction * v - torque * omega)


def test_equilibrium_and_drive_direction() -> None:
    """核对静止平衡、正转矩驱动方向、重力失稳和镜像运动。"""
    plant = WheelLeg()
    assert plant.advance(ZERO, (0.0,), 0.0) == ZERO
    positive = plant.advance(ZERO, (0.1,), 0.0)
    assert positive[1] > 0 > positive[3]
    assert plant.advance(ZERO, (-0.1,), 0.0) == pytest.approx(
        tuple(-x for x in positive)
    )
    assert plant.derivative((0.0, 0.0, 0.01, 0.0), 0.0, 0.0)[3] > 0


def test_linearization() -> None:
    """对状态四列和转矩一列做中心差分，核对直立点的连续模型。"""
    pytest.importorskip("numpy")
    plant = WheelLeg()
    model = linear_model()
    assert model.dt is None
    step = 1e-6
    for column in range(5):
        delta = tuple(float(i == column) for i in range(5))
        pos = tuple(step * x for x in delta)
        neg = tuple(-x for x in pos)
        upper = plant.derivative(pos[:4], pos[4], 0.0)
        lower = plant.derivative(neg[:4], neg[4], 0.0)
        slope = tuple((a - b) / (2 * step) for a, b in zip(upper, lower, strict=True))
        assert model.evaluate(delta[:4], delta[4:]) == pytest.approx(slope, rel=1e-8)


@pytest.mark.parametrize("sign", [-1, 1])
def test_torque_limit(sign: int) -> None:
    """按方向 sign 检查总转矩 ±0.6 N·m 限幅及限幅后的真实状态。"""
    plant = WheelLeg()
    assert plant.states == CartPole.states and plant.targets == CartPole.targets
    assert (plant.dt, plant.steps) == (0.02, 300)
    sim = Simulator(cases()[0], plant=plant)
    sim.reset()
    result = sim.step((9.0 * sign,))
    assert sim.actuator.saturated and result.applied == (0.6 * sign,)
    assert result.state == plant.advance(plant.initial, (0.6 * sign,), 0.0)


@pytest.mark.parametrize("method", ["lqr", "ppo", "sac", "raw-ppo", "raw-sac"])
def test_feedback(method: str) -> None:
    """按控制器名称 method 检查直立零点和左右倾斜的纠偏方向。"""
    if not method.startswith("raw-"):
        pytest.importorskip("scipy")
    policy = controller(method)
    policy.reset()
    target = (0.0, 0.0)
    assert policy.act(ZERO, target) == pytest.approx((0.0,))
    positive = policy.act((0.0, 0.0, 0.01, 0.0), target)[0]
    assert positive > 0
    negative = policy.act((0.0, 0.0, -0.01, 0.0), target)[0]
    assert positive == pytest.approx(-negative)


@pytest.mark.parametrize("method", ["ppo", "sac"])
def test_force_to_torque(method: str) -> None:
    """按算法名 method 验证原网络的力经轮半径换算，且控制器使用目标偏差。"""
    obs = (0.08, -0.03, 0.02, -0.01)
    target = (0.1, 0.01)
    error = (obs[0] - target[0], obs[1], obs[2] - target[1], obs[3])
    policy = load_balance(method, 22)
    force = policy.act(error, (0.0, 0.0))[0]
    raw = controller("raw-" + method, seed=22)
    assert raw.act(obs, target) == pytest.approx((0.06 * force,))


def test_development_cases() -> None:
    """检查四种工况各六例，仅使用开发集且每条轨迹种子唯一。"""
    samples = cases()
    assert all(c.split == "dev" and c.task == "wheel_leg" for c in samples)
    assert len({c.seed for c in samples}) == 24
    assert Counter(c.group for c in samples) == {
        "nominal": 6,
        "noise": 6,
        "parameters": 6,
        "disturbance": 6,
    }


@pytest.mark.parametrize("method", ["lqr", "ppo", "sac"])
def test_nominal_balance(method: str) -> None:
    """检查控制器 method 在标称小倾角开发工况上能在终点连续稳定。"""
    pytest.importorskip("scipy")
    case = next(case for case in cases() if case.group == "nominal")
    plant = WheelLeg(case.variant, case.scale)
    sim = Simulator(case, plant=plant)
    obs, target = sim.reset()
    policy = controller(method)
    policy.reset()
    while not sim.done:
        result = sim.step(policy.act(obs, target))
        obs, target = result.observation, result.target
    assert sim.index == plant.steps and result.success


def test_replay(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在临时目录复算单个开发工况，检查只读行为及状态、转矩篡改拒绝。"""
    pytest.importorskip("scipy")
    monkeypatch.setattr(wheel_leg, "cases", lambda: cases()[:1])
    out = tmp_path / "wheel"
    summary = wheel_leg.run(out)
    records = out / "episodes.jsonl"
    before = records.read_bytes()
    assert wheel_leg.run(out, verify=True) == summary
    assert records.read_bytes() == before

    lines = before.decode("utf-8").splitlines()
    assert len(lines) == len(summary) == 13
    for field in ("state_after", "applied"):
        first = json.loads(lines[0])
        first["trace"][1][field][0] += 0.01
        changed = [json.dumps(first), *lines[1:]]
        records.write_text("\n".join(changed) + "\n", encoding="utf-8")
        with pytest.raises(ValueError, match="逐拍"):
            wheel_leg.run(out, verify=True)
