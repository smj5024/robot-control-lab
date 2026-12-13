"""在四个直立平衡教学工况上运行 LQR，可选配对 PID。"""

from __future__ import annotations

from math import radians
from pathlib import Path
from typing import Any

from controllers.traditional.lqr import LQR
from controllers.traditional.pid import PID

from .benchmarks.cartpole import CONTROL_HZ, DURATION_S, CartPole, protocol_parameters
from .runner import Case, StepInput
from .study import Controller, run_study


def run_cartpole_lqr(output: Path, *, compare_pid: bool = False) -> dict[str, Any]:
    """在相同六秒无扰动工况上评测，返回汇总字典。

    output (Path) 指定新目录，compare_pid (bool) 决定是否加入 PID。
    """
    angles_deg = (5, 15, 30, 45)
    inputs = (StepInput(),) * (CONTROL_HZ * DURATION_S)
    cases = [
        Case(f"tilt-{angle:02d}deg", 0, (0.0, 0.0, radians(angle), 0.0), inputs)
        for angle in angles_deg
    ]
    angle_weight, force_weight = 1.0, 0.1

    def build_controller() -> LQR:
        """返回一个独立的四状态 LQR 控制器。"""
        return LQR(q_angle=angle_weight, r_force=force_weight)

    protocol = {
        "id": "cartpole-upright-lqr",
        "revision": "lesson-v1",
        "task": "Balance upright and return the cart to x = 0 m.",
        "initial_angles_deg": angles_deg,
        "model": protocol_parameters(),
        "controller": {
            "state_order": CartPole.observation_fields,
            "q_diagonal": [1.0, 1.0, angle_weight, 1.0],
            "r": force_weight,
            "gain": build_controller().gain,
            "discretization": (
                "forward Euler for LQR design; zero-order-held input for rollout"
            ),
        },
        "tracking_error": "angle RMSE in radians over completed physics steps",
        "control_effort": "integral of the squared applied force in N^2 s",
        "recovery_time": "no disturbance event in these cases",
    }
    controllers = [
        Controller("lqr", "traditional", "lesson-v1", None, build_controller, "lqr")
    ]
    if compare_pid:
        lqr_parameters = protocol.pop("controller")
        protocol.update(
            id="cartpole-upright-pid-lqr",
            controller_pair={"baseline": "lqr", "candidate": "pid"},
            controllers={"lqr": lqr_parameters, "pid": PID().parameters()},
        )
        controllers.append(
            Controller("pid", "traditional", "cascade-v1", None, PID, "pid")
        )

    return run_study(
        output,
        purpose="development",
        protocol=protocol,
        benchmark_factory=CartPole,
        controllers=controllers,
        cases=cases,
    )
