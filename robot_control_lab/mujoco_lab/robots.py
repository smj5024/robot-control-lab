"""小范围飞行与短步开发实验。控制对象为上游单机 XML 的第一个关键姿态。"""

from __future__ import annotations

from math import cos, pi, sin

import mujoco as mj
import numpy as np

from ..core import Vector
from ..simulation import vector
from . import advance


class RobotSim:
    """自由基座模型的固定频率适配器。

    参数和属性 model (MjModel) 为已加载的机器人，data (MjData) 保存每回合状态。
    dt (秒) 是控制周期，names 为执行器名称元组，substeps 为每拍物理步数。
    """

    dt = 0.01

    def __init__(self, model: mj.MjModel) -> None:
        """从 model (MuJoCo 模型) 创建仿真实例，无返回值。"""
        self.model = model
        self.data = mj.MjData(model)
        self.substeps = round(self.dt / model.opt.timestep)
        self.names = tuple(model.actuator(i).name for i in range(model.nu))
        if len(set(self.names)) != model.nu or not model.nkey:
            raise ValueError("需要不重复的动作名和初始姿态")
        if abs(self.dt - self.substeps * model.opt.timestep) > 1e-12:
            raise ValueError("控制周期必须是物理步长的整数倍")
        self.reset()

    def reset(self) -> Vector:
        """恢复初始姿态，返回广义位置 qpos 和速度 qvel 拼成的元组。"""
        mj.mj_resetDataKeyframe(self.model, self.data, 0)
        mj.mj_forward(self.model, self.data)
        return self.observe()

    def observe(self) -> Vector:
        """返回广义状态元组。基座位置为米，四元数的标量在前，关节角为弧度。"""
        return tuple(map(float, self.data.qpos)) + tuple(map(float, self.data.qvel))

    def step(self, action: Vector, force: Vector = (0.0, 0.0, 0.0)) -> Vector:
        """施加 action (按 names 排序的请求元组) 与基座外力 force (三维 N 元组)。

        返回推进 10 ms 后的广义状态元组。下一拍缺省外力为零。
        """
        self.data.xfrc_applied[1, :3] = vector(force, 3)
        advance(self.model, self.data, action, self.substeps)
        return self.observe()


def flight_target(t: float, moving: bool) -> Vector:
    """由时刻 t (秒)、moving (是否移动) 返回三维目标位置元组，单位 m。"""
    if moving:
        return 0.08 * sin(t), 0.08 * (1 - cos(t)), 0.4 + 0.05 * sin(t)
    return 0.05, -0.03, 0.45


class FlightPD:
    """Crazyflie 小姿态串级控制。mass、inertia 和 gear 读取自 model。

    参数 gain (float) 表示水平位置增益比例。属性 gravity 为重力加速度绝对值。
    """

    def __init__(self, model: mj.MjModel, gain: float = 1.0) -> None:
        """读取 model (MjModel) 的物理量和 gain (无量纲比例)，无返回值。"""
        expected = ("body_thrust", "x_moment", "y_moment", "z_moment")
        if tuple(model.actuator(i).name for i in range(model.nu)) != expected:
            raise ValueError("飞行控制器要求总推力和三轴力矩输入")
        self.mass = float(model.body_mass[1])
        self.gravity = float(-model.opt.gravity[2])
        self.inertia = model.body_inertia[1].copy()
        self.gear = model.actuator_gear[1:, 3:].diagonal().copy()
        self.gain = gain

    def reset(self) -> None:
        """控制器无记忆，无参数和返回值。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """用 observation (13 维广义状态)、target (三维目标位置，m) 求控制元组。

        第一个分量是机体推力 (N)，其余三个为按 XML 力矩比例换算的输入。
        """
        state = np.asarray(observation)
        error = np.asarray(target) - state[:3]
        # 接近悬停时，用四元数的小旋转近似计算姿态偏差。
        roll, pitch, yaw = 2 * state[4:7] * np.sign(state[3])
        v = state[7:10]
        ax, ay = 2.6 * self.gain * error[:2] - 2.9 * v[:2]
        phi, theta = np.clip(np.array([-ay, ax]) / self.gravity, -0.12, 0.12)
        angular_acc = np.array(
            [45 * (phi - roll), 45 * (theta - pitch), -15 * yaw]
        ) - state[10:] * (12, 12, 5)
        moments = angular_acc * self.inertia / self.gear
        vertical = self.gravity + 9 * error[2] - 5 * v[2]
        thrust = self.mass * vertical / max(0.75, cos(roll) * cos(pitch))
        return (float(thrust), *map(float, moments))


class Gait:
    """Go1 或 G1 的关节参考轨迹。模型自身的位置伺服器执行关节闭环。

    参数和属性 name (str) 为机型，gain (float) 为摆幅比例，home 为站姿向量。
    """

    def __init__(self, name: str, model: mj.MjModel, gain: float = 1.0) -> None:
        """检查 name (机型) 与 model (模型) 的轴序并保存增益 gain，无返回值。"""
        if name == "go1":
            expected = [
                f"{leg}_{joint}"
                for leg in ("FR", "FL", "RR", "RL")
                for joint in ("hip", "thigh", "calf")
            ]
        elif name == "g1":
            expected = [
                f"{leg}_{joint}_joint"
                for leg in ("left", "right")
                for joint in (
                    "hip_pitch",
                    "hip_roll",
                    "hip_yaw",
                    "knee",
                    "ankle_pitch",
                    "ankle_roll",
                )
            ]
        else:
            raise ValueError("未知足式模型")
        if [model.actuator(i).name for i in range(12)] != expected:
            raise ValueError("足式模型前 12 个关节次序与控制器不匹配")
        self.home = model.key_ctrl[0].copy()
        self.name = name
        self.gain = gain

    def reset(self) -> None:
        """相位完全由给定时刻决定，无参数和返回值。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入 observation (广义状态元组)、target (单元素步态时钟元组，秒)。

        返回按模型执行器顺序排列的关节目标角元组 (rad)。时钟为零时保持站姿。
        """
        command = self.home.copy()
        elapsed = target[0] - 0.35
        if elapsed <= 0:
            return tuple(map(float, command))
        fade = min(1.0, elapsed * 4.0)
        if self.name == "go1":
            phase = elapsed * 2 * pi * 2.3
            for leg, sign in enumerate((1, -1, -1, 1)):
                swing = fade * 0.18 * self.gain * sign * sin(phase)
                flex = fade * 0.28 * max(0.0, -sign * cos(phase))
                command[3 * leg + 1] += swing + flex / 2
                command[3 * leg + 2] -= flex
        else:
            phase = elapsed * 2 * pi * 1.434
            lean = fade * 0.042 * cos(phase)
            # 姿态误差和俯仰角速度共同修正脚踝角，降低前后倾倒风险。
            pitch = 2 * observation[5]
            rate = observation[7 + len(self.home) + 4]
            correction = -0.051 + 1.033 * (pitch + 0.15 * rate)
            for index, sign in ((0, 1), (6, -1)):
                swing = fade * 0.024 * self.gain * sign * sin(phase)
                flex = fade * 0.4 * max(0.0, -sign * cos(phase)) - 0.017 * fade
                command[index] += swing - flex / 2
                command[index + 1] += lean
                command[index + 3] += flex
                command[index + 4] += correction - swing - flex / 2
                command[index + 5] -= lean
        return tuple(map(float, command))
