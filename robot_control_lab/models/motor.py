"""直流电机速度控制，电流随电感连续变化。"""

from __future__ import annotations

from ..controls import PID
from ..core import Channel, Controller, Vector
from ..linear import LQI, StateSpace
from ._common import Experiment, rk4

RESISTANCE = 1.0  # Ω
INDUCTANCE = 0.02  # H
INERTIA = 0.002  # kg·m²
DAMPING = 0.001  # N·m·s/rad
CONSTANT = 0.1  # 在 SI 制下转矩常数与反电动势常数数值相同
VOLTAGE = 12.0


class Motor(Experiment):
    """直流电机。variant 选转速阶跃，scale 乘转动惯量，dt 单位为秒。"""

    dt = 0.01
    steps = 200
    states = (Channel("speed", "rad/s", -120, 120), Channel("current", "A", -15, 15))
    targets = states[:1]
    actions = (Channel("voltage", "V", -VOLTAGE, VOLTAGE),)
    initial = (0.0, 0.0)
    tolerance = 2.0

    def reference(self, t: float) -> Vector:
        """给定 t (float，秒)，返回从零速启动的转速阶跃目标元组，单位 rad/s。"""
        return ((30.0, -30.0, 45.0, -45.0, 60.0, -60.0)[self.variant],)

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """用 state (转速、电流)、action (电压) 两个元组推进一拍，返回新状态。

        disturbance (float) 表示带符号的轴负载，每单位为 0.08 N·m。
        """
        (voltage,) = action
        load = 0.08 * disturbance

        def derivative(x: Vector) -> Vector:
            """输入 x (转速、电流元组)，返回角加速度和电流变化率。"""
            speed, current = x
            torque = CONSTANT * current - DAMPING * speed - load
            emf = voltage - RESISTANCE * current - CONSTANT * speed
            return torque / (INERTIA * self.scale), emf / INDUCTANCE

        return rk4(state, self.dt, derivative)

    def error(self, state: Vector, target: Vector) -> float:
        """输入 state、target 元组，返回转速绝对误差 float，单位 rad/s。"""
        return abs(target[0] - state[0])

    def stable(self, state: Vector, target: Vector) -> bool:
        """根据状态和目标元组判断转速误差是否进带，返回 bool。"""
        return self.error(state, target) <= self.tolerance

    def failed(self, state: Vector) -> bool:
        """输入 state 元组，返回是否超出转速或电流范围的 bool。"""
        return abs(state[0]) > 120.0 or abs(state[1]) > 15.0


class SpeedPI(PID):
    """转速 PI，只读取速度分量。继承 PID 的增益、积分与限幅属性。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """传入 observation (转速、电流) 与 target (目标转速)，返回电压元组。"""
        speed, _ = observation
        return super().act((speed,), target)


def controller(method: str, params: dict[str, float]) -> Controller:
    """根据 method (str) 和 params (增益字典) 返回标称电机控制器。"""
    if method == "pi":
        return SpeedPI(
            params["kp"], params["ki"], dt=Motor.dt, limits=(-VOLTAGE, VOLTAGE)
        )
    system = StateSpace(
        (
            (-DAMPING / INERTIA, CONSTANT / INERTIA),
            (-CONSTANT / INDUCTANCE, -RESISTANCE / INDUCTANCE),
        ),
        ((0.0,), (1.0 / INDUCTANCE,)),
    )
    return LQI(
        system.discrete(Motor.dt),
        ((1.0, 0.0),),
        ((params["q_speed"], 0.0), (0.0, 0.1)),
        ((params["q_integral"],),),
        ((params["r_control"],),),
        limits=((-VOLTAGE, VOLTAGE),),
    )
