"""倒立摆唯一默认 MPC。起步与近直立两段共用 15 Hz 模型、执行器和推力记忆。"""

from __future__ import annotations

from copy import copy
from functools import lru_cache
from math import isfinite

import numpy as np

from .core import Vector
from .linear import StateSpace
from .mpc import LinearMPC, Prediction, Tuning
from .mpc_schedule import WeightSchedule
from .simulation import vector

LOCAL = Tuning(12, (380, 50, 2000, 0.09), slew_cost=3.05)


@lru_cache(maxsize=24)
def _prediction(spec: Tuning) -> Prediction:
    """用近直立或起步权重 spec 返回标称模型的预测矩阵，不读取仿真工况。"""
    # 包可独立安装。仅使用标称车重 1 kg、杆重 0.1 kg、半杆长 0.5 m。
    mass, pole, half, gravity = 1.1, 0.1, 0.5, 9.8
    moment = pole * half
    inertia = 4 * pole * half**2 / 3
    determinant = mass * inertia - moment**2
    # 状态按车位、车速、摆角、角速度排列。杆向右倾为正，输入为向右的力。
    a = (
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, -(moment**2) * gravity / determinant, 0.0),
        (0.0, 0.0, 0.0, 1.0),
        (0.0, 0.0, mass * moment * gravity / determinant, 0.0),
    )
    b = ((0.0,), (inertia / determinant,), (0.0,), (-moment / determinant,))
    return Prediction(StateSpace(a, b).discrete(1 / 15), spec)


class CartpoleMPC:
    """倒立摆独立预测控制。spec 为近直立权重，limit、slew、rail 为硬件边界。

    previous 保存上拍推力（N），plan 是本拍规划的推力数组，schedule 负责选权重。
    调用 act 后用 applied 回读实际值，否则下一拍沿用请求值。
    """

    def __init__(
        self,
        spec: Tuning = LOCAL,
        *,
        limit: float = 10.0,
        slew: float = 20.0,
        rail: float = 2.4,
    ) -> None:
        """用 spec 初始化。limit、slew、rail 分别为推力上限（N）、
        每拍力差上限（N）和轨道半宽（m），均须为正数。无返回值。
        """
        startup = Tuning(spec.horizon, (145, 4, 590, 0.1), slew_cost=1.5)
        hardware = dict(limit=limit, slew=slew, rail=rail)
        outer = LinearMPC(_prediction(startup), **hardware)
        inner = LinearMPC(_prediction(spec), **hardware)
        # 近直立只用一种权重，无需计算第三种权重所用的风险预测矩阵。
        self.schedule = WeightSchedule(outer, inner, inner, 0.0, np.empty((0, 5)))
        self.reset()

    def reset(self) -> None:
        """无入参。清空上回合的推力、规划与两段求解计数，无返回值。"""
        self.schedule.nominal.reset()
        self.schedule.calm.reset()
        self.previous = 0.0
        self.plan = np.zeros_like(self.schedule.nominal.plan)

    def applied(self, value: float) -> None:
        """记录执行器上拍实际推力 value（N），供切换与限差共用，无返回值。"""
        if not isfinite(value):
            raise ValueError("实际推力必须有限")
        self.previous = value

    def solve(self, error: Vector, center: float = 0.0) -> np.ndarray:
        """输入四状态误差 error（国际单位）、目标车位 center（m）。

        返回完整推力序列（N），不改变上拍实加力。
        """
        solver = self.schedule.choose(error, self.previous)
        solver.applied(self.previous)
        try:
            return solver.solve(error, center)
        except ArithmeticError:
            # 沿用零目标实验的数值退化处理。状态、上拍力和边界同时缩小十倍，
            # 规划还原到牛顿后复核每一拍硬约束，防止求解失败被当作成功。
            if center != 0.0:
                raise
            scaled = copy(solver)
            scaled.previous /= 10
            scaled.bounds = solver.bounds / 10
            plan = scaled.solve(tuple(v / 10 for v in error)) * 10
            z = np.asarray((*error, self.previous))
            change = plan - solver.prediction.free @ z
            excess = solver.g @ change + solver.gain @ z - solver.bounds
            if not np.isfinite(plan).all() or np.any(excess[: solver.hard] > 1e-7):
                raise ArithmeticError("换算后预测输入违反幅值或力差约束") from None
            return plan

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入四状态估计 observation 和目标 target（车位 m、零倾角 rad）。

        返回第一拍推力单元组（N），用上拍实际推力限制相邻变化。
        """
        x, v, theta, omega = vector(observation, 4)
        center, tilt = vector(target, 2)
        if tilt:
            raise ValueError("直立任务仅支持零倾角")
        self.plan = self.solve((x - center, v, theta, omega), center)
        self.previous = float(self.plan[0])
        return (self.previous,)
