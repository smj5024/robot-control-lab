"""在 MuJoCo 的接触模型下复用第一阶段左右轮控制器。"""

from __future__ import annotations

from math import atan2, cos, sin

import mujoco as mj
import numpy as np

from ..core import Vector
from ..simulation import vector

# 两个有独立转轴的驱动轮，前后各有一个只提供法向支持的随动球。
_CHASSIS = """
<mujoco model="robot_control_lab_rover">
  <option timestep=".002" integrator="implicitfast" cone="elliptic"/>
  <default>
    <geom friction="1 .001 .0001" solref=".006 1"/>
    <velocity kv=".45" ctrllimited="true" ctrlrange="-18 18"
              forcelimited="true" forcerange="-1.2 1.2"/>
  </default>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 .05"/>
    <body name="base" pos="0 0 .0502">
      <freejoint/>
      <geom type="box" size=".12 .115 .02" mass="1.2"/>
      <geom type="sphere" size=".012" pos=".10 0 -.0375" mass=".02"
            condim="1" priority="2"/>
      <geom type="sphere" size=".012" pos="-.10 0 -.0375" mass=".02"
            condim="1" priority="2"/>
      <body name="left" pos="0 .15 0">
        <joint name="left_axle" type="hinge" axis="0 1 0" armature=".0008"/>
        <geom type="cylinder" size=".05 .014" quat="1 1 0 0" mass=".12"/>
      </body>
      <body name="right" pos="0 -.15 0">
        <joint name="right_axle" type="hinge" axis="0 1 0" armature=".0008"/>
        <geom type="cylinder" size=".05 .014" quat="1 1 0 0" mass=".12"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <velocity name="left" joint="left_axle"/>
    <velocity name="right" joint="right_axle"/>
  </actuator>
</mujoco>
"""


def advance(
    model: mj.MjModel, data: mj.MjData, request: Vector, substeps: int
) -> Vector:
    """检查 request (请求元组)，按 model 各轴量程限幅后推进 data。

    model 和 data 分别是 MuJoCo 模型与状态，substeps 为整数物理步数。
    返回实际控制输入元组。物理引擎自动重置或出现非有限值时报告失败。
    """
    if substeps <= 0 or not np.all(model.actuator_ctrllimited):
        raise ValueError("物理步数必须为正，并为每个执行器指定限幅")
    values = vector(request, model.nu)
    data.ctrl[:] = np.clip(values, *model.actuator_ctrlrange.T)
    old_time = data.time
    mj.mj_step(model, data, nstep=substeps)
    expected = old_time + substeps * model.opt.timestep
    if (
        abs(data.time - expected) > 1e-8
        or not np.isfinite(data.qpos).all()
        or not np.isfinite(data.qvel).all()
        or any(w.number for w in data.warning)
    ):
        raise ArithmeticError("MuJoCo 仿真发生警告或状态不再有效")
    return tuple(map(float, data.ctrl))


class RoverSim:
    """两轮差速底盘，无需下载资源。属性 model 和 data 是 MuJoCo 模型及状态。

    dt (float) 为控制周期秒数，动作顺序为左、右轮目标角速度 (rad/s)。
    """

    dt = 0.05

    def __init__(self) -> None:
        """创建独立的物理状态和默认初态，无参数和返回值。"""
        self.model = mj.MjModel.from_xml_string(_CHASSIS)
        self.data = mj.MjData(self.model)
        self.reset()

    def reset(self, pose: Vector = (0.0, 0.1, 0.0)) -> Vector:
        """从 pose (x 米、y 米、航向弧度元组) 静止释放，返回五维观测元组。"""
        x, y, yaw = vector(pose, 3)
        mj.mj_resetData(self.model, self.data)
        self.data.qpos[:2] = x, y
        self.data.qpos[3:7] = cos(yaw / 2), 0.0, 0.0, sin(yaw / 2)
        mj.mj_forward(self.model, self.data)
        return self.observe()

    def observe(self) -> Vector:
        """返回 x、y、航向、车体纵向速度与航向角速度元组，使用 m、s、rad。"""
        x, y, _, qw, qx, qy, qz = self.data.qpos[:7]
        yaw = atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        vx, vy = self.data.qvel[:2]
        speed = vx * cos(yaw) + vy * sin(yaw)
        return float(x), float(y), yaw, float(speed), float(self.data.qvel[5])

    def step(self, action: Vector) -> Vector:
        """输入 action (左轮、右轮 rad/s 元组)，返回下一拍的五维观测元组。"""
        substeps = round(self.dt / self.model.opt.timestep)
        advance(self.model, self.data, action, substeps)
        return self.observe()
