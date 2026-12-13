"""冻结的 24 组倒立摆对照工况，比较 PID、LQR 和多个训练种子的强化学习策略。"""

from __future__ import annotations

import random
from collections.abc import Sequence
from math import radians
from pathlib import Path
from typing import Any

from controllers.rl import (
    DEFAULT_TRAINING_SEEDS,
    default_weight_path,
    load_verified_policy_snapshot,
)
from controllers.traditional.lqr import LQR
from controllers.traditional.pid import PID

from .benchmarks.cartpole import (
    CONTROL_HZ,
    DURATION_S,
    DisturbedCartPole,
    protocol_parameters,
)
from .runner import Case, StepInput
from .study import Controller, run_study

COMPARISON_PROTOCOL_ID = "cartpole-upright-comparison"
COMPARISON_PROTOCOL_REVISION = "benchmark-v1"
EVAL_SEEDS: tuple[int, ...] = (1001, 1002, 1003, 1004, 1005, 1006)
DEV_SEEDS: tuple[int, ...] = (201, 202, 203, 204)
TOTAL_CONTROL_STEPS = CONTROL_HZ * DURATION_S

# 脉冲在第 30 拍开始，15 Hz 下持续 3 拍，时间为 2.0 到 2.2 秒。
PULSE_START_STEP = 2 * CONTROL_HZ
PULSE_DURATION_STEPS = 3

# 四维观测噪声的基础标准差，单位依次为 m、m/s、rad、rad/s。
BASE_NOISE_STD_SI: tuple[float, float, float, float] = (
    0.004,
    0.015,
    radians(0.35),
    radians(1.5),
)

_SMALL_TILT_DEG: dict[int, float] = {
    1001: 4.0,
    1002: -4.0,
    1003: 7.0,
    1004: -7.0,
    1005: 10.0,
    1006: -10.0,
}

_LARGE_TILT_DEG: dict[int, float] = {
    1001: 16.0,
    1002: -16.0,
    1003: 20.0,
    1004: -20.0,
    1005: 24.0,
    1006: -24.0,
}

# (x_m, theta_deg, noise_scale)
_NOISY_UPRIGHT_SPECS: dict[int, tuple[float, float, float]] = {
    1001: (0.04, 2.0, 0.75),
    1002: (-0.04, -2.0, 0.75),
    1003: (-0.06, 3.5, 1.00),
    1004: (0.06, -3.5, 1.00),
    1005: (0.08, 5.0, 1.25),
    1006: (-0.08, -5.0, 1.25),
}

_IMPULSE_FORCE_N: dict[int, float] = {
    1001: 3.0,
    1002: -3.0,
    1003: 4.5,
    1004: -4.5,
    1005: 6.0,
    1006: -6.0,
}

_DEV_SMALL_TILT_DEG: dict[int, float] = {
    201: 5.5,
    202: -5.5,
    203: 8.5,
    204: -8.5,
}

_DEV_LARGE_TILT_DEG: dict[int, float] = {
    201: 14.0,
    202: -14.0,
    203: 19.0,
    204: -19.0,
}

_DEV_NOISY_SPECS: dict[int, tuple[float, float, float]] = {
    201: (0.05, 2.5, 0.85),
    202: (-0.05, -2.5, 0.85),
    203: (-0.07, 4.0, 1.15),
    204: (0.07, -4.0, 1.15),
}

_DEV_IMPULSE_FORCE_N: dict[int, float] = {
    201: 3.5,
    202: -3.5,
    203: 5.25,
    204: -5.25,
}


def _quiet_inputs() -> tuple[StepInput, ...]:
    """返回整回合无噪声、无扰动的 StepInput 元组。"""
    return (StepInput(),) * TOTAL_CONTROL_STEPS


def _noise_inputs(seed: int, scale: float) -> tuple[StepInput, ...]:
    """用 seed (int) 和 scale (float) 预生成逐拍噪声，返回 StepInput 元组。"""
    rng = random.Random(seed)
    return tuple(
        StepInput(
            noise=tuple(rng.gauss(0.0, sigma * scale) for sigma in BASE_NOISE_STD_SI),
        )
        for _ in range(TOTAL_CONTROL_STEPS)
    )


def _pulse_inputs(force_n: float) -> tuple[StepInput, ...]:
    """用 force_n (float，N) 生成固定时间窗的外力脉冲，返回 StepInput 元组。"""
    pulse_end = PULSE_START_STEP + PULSE_DURATION_STEPS
    return tuple(
        StepInput(
            disturbance=(force_n,) if PULSE_START_STEP <= step < pulse_end else ()
        )
        for step in range(TOTAL_CONTROL_STEPS)
    )


def build_comparison_cases() -> tuple[Case, ...]:
    """返回四类左右平衡的正式 Case 元组，共 24 个。"""
    quiet = _quiet_inputs()
    cases: list[Case] = []

    for seed in EVAL_SEEDS:
        cases.append(
            Case(
                "small-tilt",
                seed,
                (0.0, 0.0, radians(_SMALL_TILT_DEG[seed]), 0.0),
                quiet,
            )
        )
    for seed in EVAL_SEEDS:
        cases.append(
            Case(
                "large-tilt",
                seed,
                (0.0, 0.0, radians(_LARGE_TILT_DEG[seed]), 0.0),
                quiet,
            )
        )
    for seed in EVAL_SEEDS:
        x_m, theta_deg, scale = _NOISY_UPRIGHT_SPECS[seed]
        cases.append(
            Case(
                "noisy-upright",
                seed,
                (x_m, 0.0, radians(theta_deg), 0.0),
                _noise_inputs(seed, scale),
            )
        )
    for seed in EVAL_SEEDS:
        cases.append(
            Case(
                "impulse-disturbance",
                seed,
                (0.0, 0.0, 0.0, 0.0),
                _pulse_inputs(_IMPULSE_FORCE_N[seed]),
            )
        )

    return tuple(cases)


def build_development_cases() -> tuple[Case, ...]:
    """返回独立开发集的 16 个 Case，供选择强化学习检查点使用。"""
    quiet = _quiet_inputs()
    cases: list[Case] = []

    for seed in DEV_SEEDS:
        cases.append(
            Case(
                "dev-small-tilt",
                seed,
                (0.0, 0.0, radians(_DEV_SMALL_TILT_DEG[seed]), 0.0),
                quiet,
            )
        )
    for seed in DEV_SEEDS:
        cases.append(
            Case(
                "dev-large-tilt",
                seed,
                (0.0, 0.0, radians(_DEV_LARGE_TILT_DEG[seed]), 0.0),
                quiet,
            )
        )
    for seed in DEV_SEEDS:
        x_m, theta_deg, scale = _DEV_NOISY_SPECS[seed]
        cases.append(
            Case(
                "dev-noisy-upright",
                seed,
                (x_m, 0.0, radians(theta_deg), 0.0),
                _noise_inputs(seed, scale),
            )
        )
    for seed in DEV_SEEDS:
        cases.append(
            Case(
                "dev-impulse-disturbance",
                seed,
                (0.0, 0.0, 0.0, 0.0),
                _pulse_inputs(_DEV_IMPULSE_FORCE_N[seed]),
            )
        )

    return tuple(cases)


def development_case_keys() -> tuple[tuple[str, int], ...]:
    """返回开发集保留的 (工况名, 整数种子) 对组成的元组。"""
    return tuple((case.scenario, case.seed) for case in build_development_cases())


def run_cartpole_comparison(
    output: Path,
    *,
    rl_seeds: Sequence[int] = DEFAULT_TRAINING_SEEDS,
    weights_dir: Path | None = None,
) -> dict[str, Any]:
    """将冻结的 LQR、PID 和各独立训练种子在同批工况上对照，返回汇总字典。
    output 为新目录 Path，rl_seeds 为整数序列，weights_dir 为可选权重目录 Path。
    """
    seed_list = tuple(int(seed) for seed in rl_seeds)
    if len(seed_list) < 2 or len(set(seed_list)) != len(seed_list):
        raise ValueError(
            "rl_seeds must contain at least two distinct integer training seeds"
        )

    def build_lqr() -> LQR:
        """返回使用教学版固定代价权重的独立 LQR 实例。"""
        return LQR(q_angle=1.0, r_force=0.1)

    rl_controllers: list[Controller] = []
    rl_meta_by_id: dict[str, dict[str, Any]] = {}
    for seed in seed_list:
        weight_path = default_weight_path(seed, weights_dir=weights_dir)
        if not weight_path.is_file():
            raise FileNotFoundError(
                f"Frozen RL weight file not found for seed {seed}: {weight_path}. "
                f"Train it first with `python -m controllers.rl train --seed {seed}`."
            )
        snapshot = load_verified_policy_snapshot(weight_path)
        if snapshot.training_seed != seed:
            raise ValueError(
                f"Weight file {weight_path} declares "
                f"training_seed={snapshot.training_seed}, "
                f"expected {seed}"
            )
        controller_id = f"ppo-seed{seed}"
        rl_controllers.append(
            Controller(
                id=controller_id,
                family="rl",
                revision=snapshot.revision,
                training_seed=seed,
                build=snapshot.build,
                method=snapshot.method,
            )
        )
        rl_meta_by_id[controller_id] = {
            "weight_file": weight_path.name,
            "file_sha256": snapshot.file_sha256,
            "inference_sha256": snapshot.inference_sha256,
            "weights_sha256": snapshot.weights_sha256,
            "training_seed": seed,
            "method": snapshot.method,
            "protocol_revision": snapshot.protocol_revision,
            "action_scale_n": snapshot.action_scale_n,
            "obs_scale": list(snapshot.obs_scale),
            "obs_clip": snapshot.obs_clip,
        }

    controllers: list[Controller] = [
        Controller("lqr", "traditional", "lesson-v1", None, build_lqr, "lqr"),
        Controller("pid", "traditional", "cascade-v1", None, PID, "pid"),
        *rl_controllers,
    ]

    protocol: dict[str, Any] = {
        "id": COMPARISON_PROTOCOL_ID,
        "revision": COMPARISON_PROTOCOL_REVISION,
        "task": (
            "Balance the nonlinear cart-pole upright "
            "at x = 0 m across four frozen scenario classes."
        ),
        "observation": (
            "4D SI state (x [m], v [m/s], theta [rad], omega [rad/s]) "
            "with optional additive noise."
        ),
        "action": (
            "Scalar horizontal motor force in N, clipped by runner "
            "to [-10, +10] N; external pulses add after clipping."
        ),
        "termination": (
            "Failure on |x| > 2.4 m or |theta| > pi/2 rad; "
            "success requires completing 6.0 s "
            "with final 375 physics steps (0.5 s) inside |x|<=0.02 m, |v|<=0.05 m/s, "
            "|theta|<=1 deg, |omega|<=5 deg/s; otherwise timeout."
        ),
        "metrics": (
            "stability_rate over all episodes; tracking_error (angle RMSE, rad) and "
            "control_effort (motor force^2 integral, N^2 s, "
            "excluding external disturbance) "
            "over successful episodes; recovery_time "
            "from pulse end to first 375-step band "
            "confirmation with no-event and unrecovered counts reported separately."
        ),
        "review": (
            "Frozen in docs/experiment-protocol.md "
            "before RL training and formal evaluation."
        ),
        "report_recovery_events": True,
        "controller_pair": {"baseline": "lqr", "candidate": "pid"},
        "evaluation_seeds": list(EVAL_SEEDS),
        "scenario_classes": [
            "small-tilt",
            "large-tilt",
            "noisy-upright",
            "impulse-disturbance",
        ],
        "model": protocol_parameters(allow_disturbance=True),
        "controllers": {
            "lqr": {
                "revision": "lesson-v1",
                "q_diagonal": [1.0, 1.0, 1.0, 1.0],
                "r": 0.1,
                "gain": list(build_lqr().gain),
            },
            "pid": {"revision": "cascade-v1", **PID().parameters()},
            "rl": rl_meta_by_id,
        },
    }

    return run_study(
        output,
        purpose="comparison",
        protocol=protocol,
        benchmark_factory=DisturbedCartPole,
        controllers=controllers,
        cases=build_comparison_cases(),
        development_cases=development_case_keys(),
    )
