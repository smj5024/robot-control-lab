"""倒立摆逐拍奖励只依赖真实状态、稳定带、电机推力及越界结果，独立于 PID 和 LQR。"""

from __future__ import annotations

from math import exp

from harness.benchmarks.cartpole import FORCE_LIMIT, State, is_in_stable_band


def compute_reward(
    state: State,
    *,
    requested_action: float,
    applied_action: float,
    failed: bool,
) -> float:
    """按冻结协议计算本拍回报 float。输入 state (四维真值元组)、
    requested_action 与 applied_action (float，请求与实际力，N)、failed (bool)。
    """
    x, v, theta, omega = state
    coarse_penalty = (
        0.35 * (x / 1.0) ** 2
        + 0.08 * (v / 1.5) ** 2
        + 1.20 * (theta / 0.5) ** 2
        + 0.12 * (omega / 1.5) ** 2
    )
    precise_dist_sq = (
        (x / 0.08) ** 2 + (v / 0.20) ** 2 + (theta / 0.05) ** 2 + (omega / 0.25) ** 2
    )
    precise_bonus = 0.80 * exp(-min(precise_dist_sq, 60.0))
    band_bonus = 0.50 if is_in_stable_band(state) else 0.0
    action_penalty = (
        0.03 * (applied_action / FORCE_LIMIT) ** 2
        + 0.005 * (requested_action / FORCE_LIMIT) ** 2
    )
    terminal_penalty = 15.0 if failed else 0.0
    return (
        1.0
        + precise_bonus
        + band_bonus
        - coarse_penalty
        - action_penalty
        - terminal_penalty
    )
