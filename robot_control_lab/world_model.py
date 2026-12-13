"""轮式世界模型开发实验。以 MuJoCo 为数据源，在车体坐标系拟合动力学。"""

from __future__ import annotations

import argparse
import json
import platform
from dataclasses import dataclass, replace
from math import cos, dist, pi, sin, sqrt
from pathlib import Path
from statistics import fmean
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from .cases import Scenario
from .controls import clamp, wrap_angle
from .core import Controller, Vector
from .models import defaults, make_controller
from .models.rover import RADIUS, TRACK, Rover
from .mujoco_lab import RoverSim
from .mujoco_lab.benchmark import rover_episode
from .simulation import Simulator, vector

TRAIN = tuple(range(3101, 3113))
VALIDATION = tuple(range(3201, 3205))
DEVELOPMENT = (0, 1)
HOLDOUT = (2, 3, 4, 5)
GAINS = (1.0, 1.5, 2.0)
RIDGE = 1e-4


@dataclass(frozen=True)
class Trajectory:
    """一次独立采样。参数与属性 seed 是整数种子，states、actions 是元组序列。

    states 为 T+1 个 (x, y, 航向, 车速, 角速度)，单位 m、rad、s。
    actions 为 T 个实际输入 (左轮, 右轮)，单位 rad/s。
    """

    seed: int
    states: tuple[Vector, ...]
    actions: tuple[Vector, ...]

    def __post_init__(self) -> None:
        """检查初态和每拍的动作、结果一一对应，不返回值。"""
        if not self.actions or len(self.states) != len(self.actions) + 1:
            raise ValueError("轨迹需要初态和每个动作对应的下一状态")


def collect(seed: int) -> Trajectory:
    """从整数 seed 独立采集 120 拍，返回包含 MuJoCo 实际指令的 Trajectory。"""
    rng = np.random.default_rng(seed)
    sim = RoverSim()
    states = [sim.reset((0.0, 0.0, float(rng.uniform(-pi, pi))))]
    actions = []
    for _ in range(24):
        mean, turn = rng.uniform(-12, 12), rng.uniform(-6, 6)
        for _ in range(5):
            states.append(sim.step((mean - turn, mean + turn)))
            actions.append(tuple(map(float, sim.data.ctrl)))
    return Trajectory(seed, tuple(states), tuple(actions))


def _features(state: Vector, action: Vector) -> Vector:
    """由五维状态 state、左右轮速 action 元组返回八维特征，单位采用 m、rad、s。"""
    _, _, _, v, w = vector(state, 5)
    left, right = (clamp(a, -18.0, 18.0) for a in vector(action, 2))
    # 正差速对应逆时针。转换成车体速度量纲后，补入有限加速和转向耦合特征。
    drive = RADIUS * (left + right) / 2
    turn = RADIUS * (right - left) / TRACK
    dv, dw = drive - v, turn - w
    return (
        v,
        w,
        dv,
        dw,
        clamp(dv, -0.30, 0.30),
        dw * max(0.0, 1.0 - 2.0 * abs(dv)),
        v * w,
        drive * turn,
    )


@dataclass(frozen=True, kw_only=True)
class LearnedRover(Rover):
    """标称平地动力学。参数和属性 weights 是 8×5 浮点系数矩阵。

    继承的 variant 是目标编号，scale 固定为 1，slip 为假，仅支持标称开发。
    """

    weights: NDArray[np.float64]

    def __post_init__(self) -> None:
        """检查训练域和系数矩阵，非法参数抛出 ValueError，无返回值。"""
        super().__post_init__()
        if self.slip or self.scale != 1.0 or self.variant not in DEVELOPMENT:
            raise ValueError("预测模型仅用于标称开发轨迹")
        if self.weights.shape != (8, 5) or not np.isfinite(self.weights).all():
            raise ValueError("需要 8×5 有限系数")

    def advance(
        self, state: Vector, action: Vector, disturbance: float = 0.0
    ) -> Vector:
        """输入五维 state、左右轮速 action 和外扰 disturbance (float，仅支持零)。

        返回 50 ms 后的五维观测元组，单位 m、rad、s，无需访问仿真器。
        """
        if disturbance != 0.0:
            raise ValueError("训练数据没有外扰")
        forward, side, turn, v, w = _features(state, action) @ self.weights
        x, y, yaw, _, _ = state
        # 以本拍车头为纵轴、左侧为横轴，旋回世界系后累积位姿。
        return (
            float(x + forward * cos(yaw) - side * sin(yaw)),
            float(y + forward * sin(yaw) + side * cos(yaw)),
            wrap_angle(yaw + turn),
            float(v),
            float(w),
        )


def fit(episodes: tuple[Trajectory, ...]) -> LearnedRover:
    """从非空训练轨迹元组 episodes 拟合带 L2 正则的 LearnedRover，返回模型。"""
    inputs, labels = [], []
    for episode in episodes:
        for i, action in enumerate(episode.actions):
            state = episode.states[i]
            inputs.append(_features(state, action))
            x, y, yaw, _, _ = state
            nx, ny, heading, v, w = vector(episode.states[i + 1], 5)
            dx, dy = nx - x, ny - y
            # 将世界系位移转到车体坐标，避免跨越 ±π 时出现整圈假跳变。
            forward = dx * cos(yaw) + dy * sin(yaw)
            side = -dx * sin(yaw) + dy * cos(yaw)
            labels.append((forward, side, wrap_angle(heading - yaw), v, w))
    if not inputs:
        raise ValueError("训练轨迹不能为空")
    design = np.asarray(inputs)
    gram = design.T @ design + RIDGE * np.eye(design.shape[1])
    weights = np.linalg.solve(gram, design.T @ np.asarray(labels))
    weights.flags.writeable = False
    return LearnedRover(weights=weights)


def validate(
    model: LearnedRover, episodes: tuple[Trajectory, ...], horizon: int
) -> dict[str, float]:
    """给定模型 model、验证轨迹元组 episodes 和正整数 horizon (拍)。

    返回不跨回合、不重叠窗口的末拍位置 (m) 和航向 (rad) 均方根误差等。
    """
    if type(horizon) is not int or horizon <= 0:
        raise ValueError("预测拍数应为正整数")
    position, yaw, stationary = [], [], []
    for episode in episodes:
        for end in range(horizon, len(episode.actions) + 1, horizon):
            start = end - horizon
            predicted = initial = episode.states[start]
            for action in episode.actions[start:end]:
                predicted = model.advance(predicted, action)
            actual = episode.states[end]
            position.append(dist(predicted[:2], actual[:2]) ** 2)
            yaw.append(wrap_angle(predicted[2] - actual[2]) ** 2)
            stationary.append(dist(initial[:2], actual[:2]) ** 2)
    if not position:
        raise ValueError("没有完整的验证窗口")
    return {
        "steps": horizon,
        "windows": len(position),
        "position_rmse_m": sqrt(fmean(position)),
        "yaw_rmse_rad": sqrt(fmean(yaw)),
        "stationary_position_rmse_m": sqrt(fmean(stationary)),
    }


def _policy(gain: float) -> Controller:
    """将位姿反馈的三项默认增益同乘 gain (正实数)，返回独立控制器。"""
    base = defaults("rover", "pose")
    return make_controller("rover", "pose", {k: gain * v for k, v in base.items()})


def _imagine(model: LearnedRover, gain: float, variant: int) -> dict[str, Any]:
    """用 model 在轨迹 variant (整数) 推演增益倍数 gain (float)，返回回合摘要。"""
    case = Scenario("rover", 3300 + variant, variant=variant)
    sim = Simulator(case, plant=replace(model, variant=variant))
    policy = _policy(gain)
    obs, goal = sim.reset()
    policy.reset()
    errors = []
    while not sim.done:
        step = sim.step(policy.act(obs, goal))
        errors.append(step.error**2)
        obs, goal = step.observation, step.target
    return {
        "variant": variant,
        "steps": len(errors),
        "success": step.success,
        "position_rmse_m": sqrt(fmean(errors)),
    }


def _summarize(gain: float, rows: list[dict[str, Any]]) -> dict[str, Any]:
    """输入增益倍率 gain (float) 和回合字典列表 rows，返回含失败的汇总字典。"""
    return {
        "gain": gain,
        "successes": sum(row["success"] for row in rows),
        "mean_position_rmse_m": fmean(row["position_rmse_m"] for row in rows),
        "steps": sum(row["steps"] for row in rows),
        "episodes": rows,
    }


def _physical(gain: float) -> dict[str, Any]:
    """在留出工况重新运行 MuJoCo，输入正增益倍数 gain，返回含超时和失败的摘要。"""
    rows = []
    for variant in HOLDOUT:
        episode = rover_episode(_policy(gain), "pose", variant)
        trace = episode["trace"]
        status = "success" if episode["success"] else "timeout"
        if Rover(variant).failed(trace[-1]["state_after"]):
            status = "out_of_bounds"
        rows.append(
            {
                "variant": variant,
                "steps": len(trace),
                "success": episode["success"],
                "status": status,
                "position_rmse_m": episode["position_rmse_m"],
            }
        )
    return _summarize(gain, rows)


def run() -> dict[str, Any]:
    """按固定预算采集、拟合、验证、模型内选参并回 MuJoCo 对照，返回实验字典。"""
    training = tuple(map(collect, TRAIN))
    model = fit(training)
    validation = tuple(map(collect, VALIDATION))
    errors = [validate(model, validation, h) for h in (1, 5, 20)]
    candidates = [
        _summarize(g, [_imagine(model, g, v) for v in DEVELOPMENT]) for g in GAINS
    ]
    # 仅凭预测轨迹定案。同成功数按位置误差排序，完全相同则保留较小倍率。
    selected = min(
        candidates, key=lambda row: (-row["successes"], row["mean_position_rmse_m"])
    )["gain"]
    baseline = _physical(1.0)
    chosen = _physical(selected)
    return {
        "experiment": "rover-local-ridge-v1",
        "python": platform.python_version(),
        "numpy": np.__version__,
        "mujoco": mujoco.__version__,
        "control_dt_s": RoverSim.dt,
        "variant5_speed_m_s": Rover(5).reference(0.0)[3],
        "train_seeds": TRAIN,
        "validation_seeds": VALIDATION,
        "train_transitions": sum(len(e.actions) for e in training),
        "validation_transitions": sum(len(e.actions) for e in validation),
        "ridge": RIDGE,
        "weights": model.weights.tolist(),
        "prediction": errors,
        "development_model": candidates,
        "base_pose_gains": defaults("rover", "pose"),
        "holdout_mujoco": {"baseline": baseline, "selected": chosen},
    }


class DreamerRover:
    """供 DreamerV3 的环境适配器，延迟导入上游 elements。

    task 为 straight 或 circle。属性 sim 为独立 MuJoCo 环境，task 保存参考任务，
    index 是已执行拍数，done 标识下次调用应复位。
    """

    def __init__(self, task: str) -> None:
        """使用开发轨迹名 task (str) 创建实例，不返回值。"""
        self.task = Rover(("straight", "circle").index(task))
        self.sim = RoverSim()
        self.index = 0
        self.done = True

    @property
    def obs_space(self) -> dict[str, Any]:
        """返回上游 Space 字典，含十维观测、标量奖励和三个回合标志。"""
        import elements

        return {
            "vector": elements.Space(np.float32, (10,)),
            "reward": elements.Space(np.float32),
            "is_first": elements.Space(bool),
            "is_last": elements.Space(bool),
            "is_terminal": elements.Space(bool),
        }

    @property
    def act_space(self) -> dict[str, Any]:
        """返回上游 Space 字典，含复位标志和左右轮角速度 (rad/s) 界限。"""
        import elements

        return {
            "reset": elements.Space(bool),
            "action": elements.Space(np.float32, (2,), -18.0, 18.0),
        }

    def step(self, action: dict[str, Any]) -> dict[str, Any]:
        """输入含 reset (bool)、action (二元轮速 rad/s) 的字典，返回观测字典。

        vector 连接当前状态与当拍参考，单位 m、rad、s。限时只截断，越界为终止。
        """
        first = self.done or bool(action["reset"])
        if first:
            obs = self.sim.reset()
            self.index = 0
        else:
            obs = self.sim.step(tuple(action["action"]))
            self.index += 1
        goal = self.task.reference(self.index * self.sim.dt)
        terminal = self.task.failed(obs)
        self.done = terminal or self.index >= self.task.steps
        return {
            "vector": np.asarray(obs + goal, dtype=np.float32),
            "reward": np.float32(0.0 if first else -self.task.error(obs, goal)),
            "is_first": first,
            "is_last": self.done,
            "is_terminal": terminal,
        }

    def close(self) -> None:
        """结束无渲染回合，MuJoCo 对象随实例回收，无返回值。"""
        self.done = True


def main() -> None:
    """从命令行读取可选的新 JSON 文件路径，运行并输出实验结果，无返回值。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="新建结果文件，默认打印到终端")
    args = parser.parse_args()
    if args.out is not None and args.out.exists():
        parser.error("请使用新的结果文件名")
    report = json.dumps(run(), indent=2, allow_nan=False)
    if args.out is None:
        print(report)
    else:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x", encoding="utf-8", newline="\n") as stream:
            stream.write(report + "\n")


if __name__ == "__main__":
    main()
