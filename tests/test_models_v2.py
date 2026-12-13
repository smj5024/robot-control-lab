"""模型量纲、控制方向、稳态及重置的回归检查。"""

from __future__ import annotations

import math

import pytest

from harness.benchmarks.cartpole import CartPole as TeachingCartPole
from robot_control_lab.cases import Scenario
from robot_control_lab.controls import (
    PD,
    PI,
    PID,
    CascadePID,
    LowPass,
    P,
    ResidualController,
    clamp,
    ramp,
    wrap_angle,
)
from robot_control_lab.linear import LQI, LQR, KalmanFilter, StateSpace
from robot_control_lab.models import defaults, make_controller, make_plant, methods
from robot_control_lab.models.rover import Rover
from robot_control_lab.simulation import Simulator


def test_discrete_controls() -> None:
    """检查递增、限幅、抗积分饱和及反向退出，返回 None。"""
    assert clamp(-12, -10, 10) == -10
    assert ramp(1.5, -1, 3, 2) == 2
    assert ramp(3, -1, 3, 2) == 3
    assert wrap_angle(math.pi + 0.01) == pytest.approx(0.01 - math.pi)
    assert P(2).act((0.5,), (2.0,)) == (3.0,)
    pd = PD(3, 0.5, 0.1)
    assert pd.update(0.1) == pytest.approx(0.3)
    assert pd.update(0.2) == pytest.approx(1.1)
    pi = PI(1, 1, 1, (-2, 2))
    assert pi.update(1) == 2
    assert pi.update(4, limited=False) == 5
    assert pi.integral == 1
    assert pi.update(-0.5) == 0
    pi.reset()
    assert pi.integral == 0
    with pytest.raises(ValueError):
        PID(1, dt=0)
    with pytest.raises(ValueError):
        pi.update(math.inf)


def test_cascade_and_residual() -> None:
    """验证串级环的信号顺序、残差权重和记忆重置，返回 None。"""
    cascade = CascadePID(PI(1, 2, 0.5), PD(2, 0.5, 0.5))
    assert cascade.act((1.0, 0.5), (2.0,)) == (3.0,)
    controller = ResidualController(cascade, CascadePID(P(1), P(1)), 0.5)
    controller.reset()
    assert controller.act((1.0, 0.5), (2.0,)) == (3.25,)
    with pytest.raises(ValueError):
        CascadePID(P(1), PD(1, 2, 0.5))


def test_lowpass() -> None:
    """检查低通首帧、通道长度和重置，返回 None。"""
    estimator = LowPass(0.25)
    assert estimator.update((1.0, -1.0)) == (1.0, -1.0)
    assert estimator.update((3.0, -3.0)) == (1.5, -1.5)
    with pytest.raises(ValueError):
        estimator.update((0.0,))
    estimator.reset()
    assert estimator.update((2.0,)) == (2.0,)


def test_state_space_lqr_and_lqi() -> None:
    """对照双积分器解析解，并检查连续增益和积分跟踪，返回 None。"""
    pytest.importorskip("scipy")
    system = StateSpace(((0, 1), (0, 0)), ((0,), (1,)))
    assert system.evaluate((1.0, 2.0), (4.0,)) == (2, 4)
    discrete = system.discrete(0.5)
    assert discrete.evaluate((1.0, 2.0), (4.0,)) == pytest.approx((2.5, 4.0))
    gains = LQR(system, ((1, 0), (0, 1)), ((1,),))
    assert gains.act((1.0, 1.0), (0.0, 0.0)) == pytest.approx((-1 - math.sqrt(3),))
    with pytest.raises(ValueError):
        LQR(system, ((1, 0), (0, 1)), ((0,),))
    with pytest.raises(ValueError):
        StateSpace(((1,),), ((1,), (2,)))
    lqi = LQI(discrete, ((1, 0),), ((1, 0), (0, 1)), ((1,),), ((1,),))
    state = (0.0, 0.0)
    for _ in range(80):
        state = discrete.evaluate(state, lqi.act(state, (1.0,)))
    assert state == pytest.approx((1.0, 0.0), abs=1e-6)
    lqi.reset()
    assert lqi.act((0.0, 0.0), (1.0,)) == (0.0,)


def test_kalman_prior_and_control() -> None:
    """对照标量贝叶斯更新，检查上一拍输入只在预测时使用，返回 None。"""
    pytest.importorskip("numpy")
    system = StateSpace(((1,),), ((1,),), 1.0)
    estimator = KalmanFilter(system, ((1,),), ((0,),), ((1,),), (0.0,), ((1,),))
    assert estimator.update((2.0,)) == pytest.approx((1.0,))
    assert estimator.update((5.0,), (1.0,)) == pytest.approx((3.0,))
    estimator.reset()
    assert estimator.update((2.0,)) == pytest.approx((1.0,))


def test_motor_units() -> None:
    """10 rad/s、0.1 A、1.1 V 应满足电气及转矩平衡，返回 None。"""
    plant = make_plant("motor")
    point = (10.0, 0.1)
    assert plant.advance(point, (1.1,), 0.0) == pytest.approx(point)
    assert plant.advance(point, (1.1,), 1.0)[0] < point[0]
    assert plant.advance((0.0, 0.0), (12.0,), 0.0)[0] > 0


def test_rover_symmetry_and_subject() -> None:
    """检查轮速相等时直行、反向时原地转向和预定跟拍距离，返回 None。"""
    car = Rover()
    straight = car.advance(car.initial, (5.0, 5.0), 0.0)
    assert straight[0] > 0 and straight[1:3] == car.initial[1:3]
    spin = car.advance(car.initial, (-5.0, 5.0), 0.0)
    assert spin[:2] == car.initial[:2] and spin[2] > 0
    for variant in range(6):
        car = Rover(variant)
        assert math.dist(car.subject(3), car.reference(3)[:2]) == pytest.approx(0.60)


def test_rotor_hover_and_pitch_sign() -> None:
    """检查悬停平衡、左右力矩方向及变质量响应，返回 None。"""
    plant = make_plant("rotor", 2)
    assert plant.advance(plant.initial, (4.9, 4.9), 0.0) == plant.initial
    assert plant.advance(plant.initial, (5.9, 3.9), 0.0)[2] > 0
    assert plant.advance(plant.initial, (3.9, 5.9), 0.0)[2] < 0
    heavy = make_plant("rotor", 2, 1.15)
    assert heavy.advance(heavy.initial, (4.9, 4.9), 0.0)[1] < heavy.initial[1]


def test_cartpole_matches_teaching_motion() -> None:
    """标称倒立摆与教学模型比较同一拍动作及扰动，返回 None。"""
    current = make_plant("cartpole")
    old = TeachingCartPole(allow_disturbance=True)
    old.reset(current.initial)
    old.advance(2.0, (1.0,))
    snap = old.snapshot()
    expected = tuple(snap[c.name] for c in current.states)
    assert current.advance(current.initial, (2.0,), 0.25) == expected
    varied = make_plant("cartpole", 0, 1.10)
    assert varied.advance(varied.initial, (2.0,), 0.25) != expected


@pytest.mark.parametrize("name", ("motor", "rover", "rotor", "cartpole"))
def test_nominal_control(name: str) -> None:
    """用 name (str，模型名) 检查两种基线六个标称回合的最终驻留，返回 None。"""
    for method in methods(name):
        if name in ("motor", "rotor") and method in ("lqi", "lqr"):
            pytest.importorskip("scipy")
        controller = make_controller(name, method)
        for variant in range(6):
            sim = Simulator(Scenario(name, variant, variant=variant))
            obs, reference = sim.reset()
            controller.reset()
            while not sim.done:
                transition = sim.step(controller.act(obs, reference))
                obs, reference = transition.observation, transition.target
            assert transition.success, (name, method, variant)


def test_configuration_isolation() -> None:
    """拒绝无效参数并确保调参时不会改变其他控制器的默认值，返回 None。"""
    values = defaults("motor", "pi")
    kp = values["kp"]
    values["kp"] = 2 * kp
    assert defaults("motor", "pi")["kp"] == kp
    with pytest.raises(ValueError):
        make_plant("motor", variant=6)
    with pytest.raises(ValueError):
        make_plant("rotor", scale=-0.1)
    with pytest.raises(ValueError):
        make_controller("motor", "pi", {"wrong": 1})
    with pytest.raises(ValueError):
        make_controller("motor", "pi", {"kp": math.nan})
