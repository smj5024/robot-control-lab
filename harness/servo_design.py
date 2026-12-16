"""在标称线性模型上设计倒立摆候选，开发成绩只从公共仿真器读取。"""

from __future__ import annotations

from functools import lru_cache
from math import radians

import numpy as np
from scipy.optimize import minimize

from harness.benchmarks.cartpole import CONTROL_HZ, STABLE_LIMITS, linear_model
from robot_control_lab.linear import LQR, StateSpace

DT = 1 / CONTROL_HZ
Q_KEYS = ("q_position", "q_velocity", "q_angle", "q_omega")
# 三轮分别偏重平衡、节省推力、快速回中。每轮将测量误差代价从低调至高。
EFFORT = (1.0, 2.0, 0.5)
NOISE = (0.25, 1.0, 4.0)


@lru_cache(maxsize=1)
def model() -> StateSpace:
    """返回按控制周期零阶保持的标称四维离散模型。"""
    a, b = linear_model()
    return StateSpace(a, tuple((x,) for x in b)).discrete(DT)


def closed(method: str, values: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """输入算法名和四个 Q/R 比值或五个 PID 增益，返回闭环矩阵与推力行。"""
    plant = model()
    if method == "lqr":
        force = -LQR(plant, np.diag(values), ((1.0,),)).gain[0]
        return plant.A + plant.B * force, force
    if method != "pid":
        raise ValueError("仅支持 pid 和 lqr")
    kp, ki, kd, angle, damping = values
    # 增广状态的末项为累计车位。位置误差是负车位，原 PID 先积分后施力。
    force = np.array([angle * (kp + ki * DT), angle * kd, angle, damping, angle * ki])
    matrix = np.eye(5)
    matrix[:4, :4] = plant.A
    matrix[4, 0] = DT
    matrix[:4] += plant.B * force
    return matrix, force


def proxy(log_values: np.ndarray, effort: float, noise: float, method: str) -> float:
    """用对数参数向量、用力与噪声系数和方法名计算无量纲线性设计代价。"""
    matrix, force = closed(method, np.exp(log_values))
    radius = max(abs(np.linalg.eigvals(matrix)))
    if radius >= 1:
        return 1e4 * float(radius)
    n = len(force)
    # 各列为四个独立初始偏差方向及四拍 2.4 N 脉冲的线性响应。
    basis: np.ndarray = np.zeros((n, 5))
    basis[:4, :4] = np.diag([0.07, 0.08, radians(8), 0.08])
    impulse = 2.4 * model().B[:, 0]
    response = np.empty((90, n, 5))
    for i in range(len(response)):
        response[i] = basis
        basis = matrix @ basis
        if 30 <= i < 34:
            basis[:4, 4] += impulse
    # 用响应矩阵行范数估算方差，兼顾大偏差过渡和进入稳定带后的精度。
    power = np.sum(response[:, :4] ** 2, axis=2) / np.square(STABLE_LIMITS)
    tracking = np.mean(np.log1p(power)) + 0.5 * np.mean(power[-8:])
    commands = force @ response
    effort_cost = np.sum(commands**2) + np.sum(np.diff(commands, axis=0) ** 2)
    # 估计误差作用到反馈行后的力方差，只用于设计，不作为实测指标。
    variance = np.sum((force[:4] * (0.004, 0.008, 0.003, 0.015)) ** 2)
    return float(tracking + 0.0015 * effort * effort_cost + noise * variance)


def design(method: str, index: int) -> dict:
    """给定算法名和 0 至 8 的设计序号，返回参数、线性设计过程和稳定性。"""
    if method not in ("pid", "lqr") or not 0 <= index < 9:
        raise ValueError("超过登记的算法或轮次")
    turn, slot = divmod(index, 3)
    effort, noise = EFFORT[turn], NOISE[slot]
    if method == "lqr":
        initial = [150.0, 16.0, 100.0, 4.0]
        bounds: list[tuple[float, float]] = [
            (1, 3000),
            (0.1, 500),
            (0.1, 3000),
            (0.01, 200),
        ]
    else:
        initial = [0.14, 0.004, 0.17, 48.0, 12.0]
        bounds = [(0.02, 0.6), (0.0002, 0.06), (0.04, 0.4), (20, 85), (4, 24)]
    history = [proxy(np.log(initial), effort, noise, method)]

    def record(current: np.ndarray) -> None:
        """保存当前对数参数数组的线性设计代价，供检查收敛。"""
        history.append(proxy(current, effort, noise, method))

    result = minimize(
        proxy,
        np.log(initial),
        args=(effort, noise, method),
        method="L-BFGS-B",
        bounds=np.log(bounds),
        callback=record,
        options={"maxiter": 90, "ftol": 1e-10, "gtol": 1e-6},
    )
    values = np.exp(result.x)
    matrix, force = closed(method, values)
    radius = float(max(abs(np.linalg.eigvals(matrix))))
    if radius >= 1 or not np.isfinite(result.fun):
        raise ArithmeticError("线性设计未通过稳定性检查")
    if method == "lqr":
        # 固定 Q 的迹为 4，消除整体缩放自由度，R 随状态与用力的取舍变化。
        r = 4.0 / float(sum(values))
        params = dict(zip(Q_KEYS, map(float, values * r), strict=True))
        params["r_force"] = r
    else:
        keys = ("position_kp", "position_ki", "position_kd", "angle_kp", "angle_kd")
        params = dict(zip(keys, map(float, values), strict=True))
        params["tilt_limit_rad"] = radians((12, 9, 15)[turn])
    return {
        "method": method,
        "index": index,
        "effort_weight": effort,
        "noise_weight": noise,
        "params": params,
        "force_row": force.tolist(),
        "radius": radius,
        "converged": bool(result.success),
        "message": str(result.message),
        "evaluations": int(result.nfev),
        "loss_history": history,
    }
