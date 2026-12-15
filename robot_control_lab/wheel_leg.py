"""锁腿轮足底盘的纵向模型。仅做第一阶段平地开发验证。"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass, replace
from math import cos, sin
from pathlib import Path

from controllers.traditional.lqr import LQR as CartLQR

from .balance import load_balance
from .cases import Scenario, build_cases
from .core import Channel, Vector
from .inference import FrozenPolicy
from .linear import LQR, StateSpace
from .metrics import measure
from .models._common import rk4
from .models.cartpole import CartPole
from .simulation import Simulator
from .study import SEEDS, encode, episode


@dataclass(frozen=True)
class WheelLeg(CartPole):
    """锁腿直立。variant 为初态编号，scale 同比例改变机身质量和质心惯量。

    两轮等速纯滚动。质量用 kg，腿长和轮半径用 m，惯量用 kg·m²。
    状态为轴位、轴速、机身前倾角和角速度，角度用 rad，向右为正。
    """

    dt = 0.02
    steps = 300
    actions = (Channel("torque", "N·m", -0.6, 0.6),)
    body_mass = 0.85
    wheel_mass = 0.25
    length = 0.23
    inertia = 0.012
    radius = 0.06
    drag = 0.05

    def __post_init__(self) -> None:
        """复核初态和质量，锁腿模型不接收单独的杆长变化。"""
        super().__post_init__()
        if self.length_scale is not None:
            raise ValueError("锁腿模型的质心高度固定")

    def derivative(self, state: Vector, torque: float, force: float) -> Vector:
        """给定四维状态、双轮总转矩 (N·m) 与轴上外力 (N)，返回时间导数元组。"""
        _, v, angle, omega = state
        mass = self.body_mass * self.scale
        # 两轮按均匀圆盘计算。纯滚动时转动惯量折合为半个轮组质量。
        total = mass + 1.5 * self.wheel_mass
        moment = mass * self.length
        pivot = self.inertia * self.scale + moment * self.length
        cross = moment * cos(angle)
        det = total * pivot - cross**2
        drive = torque / self.radius + force - self.drag * v
        horizontal = drive + moment * sin(angle) * omega**2
        # 电机推动轮组前进，同时给机身大小相等、方向相反的转矩。
        pitch = moment * 9.8 * sin(angle) - torque
        acceleration = (pivot * horizontal - cross * pitch) / det
        alpha = (total * pitch - cross * horizontal) / det
        return v, acceleration, omega, alpha

    def advance(self, state: Vector, action: Vector, disturbance: float) -> Vector:
        """输入四维状态、总转矩元组和无量纲扰动，返回一个控制周期后的状态。"""
        (torque,) = action

        def motion(x: Vector) -> Vector:
            """输入中间状态元组，返回本拍固定转矩和外力下的导数。"""
            return self.derivative(x, torque, 4.0 * disturbance)

        for _ in range(4):
            state = rk4(state, self.dt / 4, motion)
            if self.failed(state):
                break
        return state


def linear_model() -> StateSpace:
    """在标称机体直立点展开耦合方程，返回连续状态空间模型。"""
    body = WheelLeg()
    # 在零角度处，速度和转矩对加速度的贡献严格线性。
    _, dv, _, dw = body.derivative((0.0, 1.0, 0.0, 0.0), 0.0, 0.0)
    _, bv, _, bw = body.derivative((0.0, 0.0, 0.0, 0.0), 1.0, 0.0)
    moment = body.body_mass * body.length
    total = body.body_mass + 1.5 * body.wheel_mass
    pivot = body.inertia + moment * body.length
    gravity = moment * 9.8 / (total * pivot - moment**2)
    return StateSpace(
        (
            (0.0, 1.0, 0.0, 0.0),
            (0.0, dv, -moment * gravity, 0.0),
            (0.0, 0.0, 0.0, 1.0),
            (0.0, dw, total * gravity, 0.0),
        ),
        ((0.0,), (bv,), (0.0,), (bw,)),
    )


def gains() -> Vector:
    """按标称模型、采样周期和总转矩求离散 LQR，返回四个反馈系数。"""
    import numpy as np

    model = linear_model().discrete(WheelLeg.dt)
    # 用允许的偏差与转矩作为权重尺度。各工况沿用同一个标称增益。
    q = np.diag([1 / 0.1**2, 1 / 0.3**2, 1 / 0.1**2, 1 / 1.0**2])
    regulator = LQR(model, q, ((1 / 0.6**2,),))
    return tuple(map(float, -regulator.gain[0]))


@dataclass(frozen=True)
class BalanceDrive:
    """机身直立控制。factors 为四通道系数，policy 为可选的倒立摆网络。"""

    factors: Vector
    policy: FrozenPolicy | None = None

    def reset(self) -> None:
        """静态反馈没有跨回合状态。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """从观测四元组及轴位、倾角目标计算总转矩，返回 N·m 单元素元组。"""
        x, v, theta, omega = observation
        position, angle = target
        errors = (x - position, v, theta - angle, omega)
        z = tuple(k * e for k, e in zip(self.factors, errors, strict=True))
        if self.policy is None:
            return (sum(z),)
        (force,) = self.policy.act(z, (0.0, 0.0))
        return (WheelLeg.radius * force,)


def controller(method: str, seed: int = 11) -> BalanceDrive:
    """输入方法名与整数种子，返回标称反馈或带固定输入缩放的冻结网络。"""
    if method == "lqr":
        return BalanceDrive(gains())
    name = method.removeprefix("raw-")
    policy = load_balance(name, seed)
    if method.startswith("raw-"):
        return BalanceDrive((1.0,) * 4, policy)
    # 两机型的零点反馈量纲不同。用两套设计增益匹配初始斜率，
    # 保留实际训练后的变化。控制时不再求解 LQR，也不叠加纠偏项。
    r = 0.03 if name == "sac" else 0.1
    source = CartLQR(r_force=r).gain
    factors = tuple(
        -k / (WheelLeg.radius * s) for k, s in zip(gains(), source, strict=True)
    )
    return BalanceDrive(factors, policy)


def cases() -> tuple[Scenario, ...]:
    """登记四组各六例独立开发工况。只沿用刺激强度，不复用保留组的随机种子。"""
    return tuple(
        replace(
            case,
            task="wheel_leg",
            seed=case.seed + 30000,
            scale=1.12 if case.group == "parameters" else 1.0,
        )
        for case in build_cases("cartpole", "dev")
    )


def compare_row(record: dict, replay: dict) -> None:
    """对照原记录和复算字典，仅保留原机耗时，遇到任一状态或动作差异时报错。"""
    for before, after in zip(record["trace"], replay["trace"], strict=True):
        elapsed = before["inference_ns"]
        if type(elapsed) is not int or elapsed < 0:
            raise ValueError("推理时间必须是非负整数")
        after["inference_ns"] = elapsed
    replay["metrics"] = measure("wheel_leg", replay["trace"], WheelLeg.dt)
    if encode(record) != encode(replay):
        raise ValueError("开发组逐拍复算不一致")


def run(out: Path, *, verify: bool = False) -> dict:
    """在目录 out 写入或复验开发记录，返回各场景通过数。verify 为真时只读。"""
    roster = {"lqr": controller("lqr")}
    for name in ("raw-ppo", "raw-sac", "ppo", "sac"):
        for seed in SEEDS:
            roster[f"{name}-{seed}"] = controller(name, seed)
    plan = cases()
    manifest = {
        "experiment": "wheel-leg-dev-1",
        "split": "dev",
        "cases": [asdict(c) for c in plan],
        "controllers": {
            name: {
                "factors": d.factors,
                "policy": d.policy.sha256 if d.policy else None,
            }
            for name, d in roster.items()
        },
        "dt": WheelLeg.dt,
        "steps": WheelLeg.steps,
        "actions": [asdict(a) for a in WheelLeg.actions],
    }
    metadata = out / "manifest.json"
    if verify:
        if metadata.read_text(encoding="utf8") != encode(manifest):
            raise ValueError("模型、控制策略或工况已变化")
    else:
        out.mkdir(parents=True, exist_ok=False)
        metadata.write_text(encode(manifest), encoding="utf8")
    results = {}
    with (out / "episodes.jsonl").open("r" if verify else "x", encoding="utf8") as log:
        for name, drive in roster.items():
            counts = dict.fromkeys(
                (
                    "success",
                    "timeout",
                    "failure",
                    "nominal",
                    "noise",
                    "parameters",
                    "disturbance",
                ),
                0,
            )
            for case in plan:
                sim = Simulator(case, plant=WheelLeg(case.variant, case.scale))
                row = episode(sim, drive, name)
                if verify:
                    compare_row(json.loads(log.readline()), row)
                else:
                    log.write(encode(row) + "\n")
                counts[row["status"]] += 1
                if row["status"] == "success":
                    counts[case.group] += 1
            results[name] = counts
        if verify and log.readline():
            raise ValueError("存在未登记的额外回合")
    summary = out / "summary.json"
    if verify:
        if summary.read_text(encoding="utf8") != encode(results):
            raise ValueError("轮足开发组汇总不一致")
    else:
        summary.write_text(encode(results), encoding="utf8")
    return results


def main() -> None:
    """按 --out 指定的全新目录运行锁腿开发对照，在终端显示统计。"""
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--out", type=Path)
    group.add_argument("--verify", type=Path)
    args = parser.parse_args()
    print(
        json.dumps(
            run(args.out or args.verify, verify=args.verify is not None), indent=2
        )
    )


if __name__ == "__main__":
    main()
