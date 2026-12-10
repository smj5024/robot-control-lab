"""Pure physical dense reward for reward-driven RL cart-pole balance training.

This reward depends exclusively on the true physical state, stability band membership,
motor force, and out-of-bounds termination. It uses no PID or LQR signal.
"""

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
    """Compute the frozen per-step physical reward documented in docs/experiment-protocol.md."""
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
    return 1.0 + precise_bonus + band_bonus - coarse_penalty - action_penalty - terminal_penalty
