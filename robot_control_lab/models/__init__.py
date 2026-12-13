"""按模型名构建实验对象和控制器。"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import asdict
from math import isfinite

from controllers.traditional.pid import PIDGains

from ..core import Controller, Plant
from . import motor
from .cartpole import Balance, CartPole
from .motor import Motor
from .rotor import Rotor, RotorLQR, RotorPID
from .rover import Follower, Rover

_MODELS: dict[str, Callable[[int, float], Plant]] = {
    "motor": Motor,
    "rover": Rover,
    "rotor": Rotor,
    "cartpole": CartPole,
}
_PARAMETERS: dict[str, dict[str, dict[str, float]]] = {
    "motor": {
        "pi": {"kp": 0.36, "ki": 3.0},
        "lqi": {"q_speed": 0.25, "q_integral": 50.0, "r_control": 1.0},
    },
    "rover": {
        "pursuit": {"k_position": 2.0, "lookahead": 0.35},
        "pose": {"k_position": 2.0, "k_lateral": 15.0, "k_heading": 3.0},
    },
    "rotor": {
        "pid": {
            "position_kp": 4.0,
            "position_kd": 3.4,
            "height_kp": 10.0,
            "height_ki": 4.0,
            "height_kd": 5.0,
            "angle_kp": 100.0,
            "angle_kd": 16.0,
        },
        "lqr": {"q_position": 32.0, "q_angle": 10.0, "r_control": 0.5},
    },
    "cartpole": {
        "pid": asdict(PIDGains()),
        "lqr": {"q_angle": 1.0, "r_force": 0.1},
    },
}


def make_plant(name: str, variant: int = 0, scale: float = 1.0) -> Plant:
    """传入 name (str)、轨迹 variant (int 0..5) 和偏差 scale (float)，返回 Plant。"""
    if name not in _MODELS:
        raise ValueError(f"未知模型 {name}")
    return _MODELS[name](variant, scale)


def methods(name: str) -> tuple[str, str]:
    """给定模型名 name (str)，返回两种经典控制器名称组成的元组。"""
    if name not in _PARAMETERS:
        raise ValueError(f"未知模型 {name}")
    first, second = _PARAMETERS[name]
    return first, second


def defaults(name: str, method: str) -> dict[str, float]:
    """按模型名 name 和算法名 method (str) 返回可独立修改的参数字典。"""
    if method not in methods(name):
        raise ValueError(f"模型 {name} 不支持控制器 {method}")
    return _PARAMETERS[name][method].copy()


def make_controller(
    name: str, method: str, params: dict[str, float] | None = None
) -> Controller:
    """用 name、method (str) 和 params (可选增益字典) 创建独立 Controller。"""
    gains = defaults(name, method)
    if params is not None:
        if params.keys() - gains.keys():
            raise ValueError(f"未知控制参数 {sorted(params.keys() - gains.keys())}")
        positive = {"r_force", "r_control", "lookahead", "tilt_limit_rad", "q_integral"}
        if any(
            type(v) not in (float, int)
            or not isfinite(v)
            or v < 0
            or (v == 0 and k in positive)
            for k, v in params.items()
        ):
            raise ValueError("增益或权重不在允许范围内")
        gains.update(params)
    if name == "motor":
        return motor.controller(method, gains)
    if name == "rover":
        return Follower(method, gains)
    if name == "rotor":
        return RotorPID(gains) if method == "pid" else RotorLQR(gains)
    return Balance(method, gains)
