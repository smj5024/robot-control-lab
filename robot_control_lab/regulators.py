"""倒立摆调参使用的经典控制器。旧版模型和教学参数保持不变。"""

from __future__ import annotations

from functools import lru_cache
from math import isfinite

from harness.benchmarks.cartpole import CONTROL_HZ, linear_model

from .core import Controller, Vector
from .linear import LQR, StateSpace
from .models import make_controller
from .simulation import vector


@lru_cache(maxsize=128)
def _design(
    q_diag: Vector, r_force: float, discretization: str
) -> tuple[Vector, float]:
    """用 Q 对角四元组、R 标量和离散化名称求增益元组与标称闭环谱半径。"""
    import numpy as np

    a, b = linear_model()
    dt = 1.0 / CONTROL_HZ
    continuous = StateSpace(a, tuple((value,) for value in b))
    # 仿真每拍保持恒力。即使用欧拉法设计，稳定性也按零阶保持的模型复核。
    sampled = continuous.discrete(dt)
    design = sampled
    if discretization == "euler":
        design = StateSpace(np.eye(4) + continuous.A * dt, continuous.B * dt, dt)

    gain = LQR(design, np.diag(q_diag), ((r_force,),)).gain
    poles = np.linalg.eigvals(sampled.A - sampled.B @ gain)
    radius = float(np.max(np.abs(poles)))
    if not isfinite(radius) or radius >= 1:
        raise ValueError("标称离散闭环不稳定")
    return tuple(map(float, gain[0])), radius


class MatrixLQR:
    """倒立摆离散 LQR，按状态误差输出推力。

    q_diag、r_force 是四项状态权重和单输入权重，discretization 是设计方法。
    gain 保存 u = -K e 中的 K，radius 为标称采样闭环谱半径。
    """

    def __init__(
        self,
        *,
        q_position: float = 1.0,
        q_velocity: float = 1.0,
        q_angle: float = 1.0,
        q_omega: float = 1.0,
        r_force: float = 0.1,
        discretization: str = "zoh",
    ) -> None:
        """按位置、速度、杆角、角速度和推力设置五项正权重 (float)。

        各误差用 m、m/s、rad、rad/s，推力用 N。discretization (str)
        可选零阶保持 zoh 或教学近似 euler。初始化并求反馈增益。
        """
        self.q_diag = vector((q_position, q_velocity, q_angle, q_omega), 4)
        (self.r_force,) = vector((r_force,), 1)
        if min(*self.q_diag, self.r_force) <= 0:
            raise ValueError("Q 对角权重和 R 必须为正数")
        if discretization not in ("zoh", "euler"):
            raise ValueError("离散化方法须为 zoh 或 euler")
        self.discretization = discretization
        self.gain, self.radius = _design(self.q_diag, self.r_force, discretization)

    def reset(self) -> None:
        """固定增益没有跨回合状态，无需重置。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """接收四维观测和位置、杆角目标元组，返回一维推力请求元组 (N)。"""
        x, v, theta, omega = vector(observation, 4)
        position, tilt = vector(target, 2)
        error = x - position, v, theta - tilt, omega
        # 推力限幅由共用执行器实现，轨迹保留控制器原始请求。
        return (-sum(k * e for k, e in zip(self.gain, error, strict=True)),)


def regulator(method: str, params: dict[str, float]) -> Controller:
    """按 method (pid 或 lqr) 和 SI 制参数字典创建独立的直立控制器。"""
    if method == "pid":
        return make_controller("cartpole", "pid", params)
    if method == "lqr":
        allowed = {"q_position", "q_velocity", "q_angle", "q_omega", "r_force"}
        if params.keys() - allowed:
            raise ValueError("不支持的倒立摆 LQR 权重")
        return MatrixLQR(discretization="zoh", **params)
    raise ValueError(f"倒立摆经典控制器只支持 pid 与 lqr，收到 {method}")
