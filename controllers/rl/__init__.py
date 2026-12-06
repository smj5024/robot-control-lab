"""Reward-driven RL controllers (PPO-Clip MLP) for upright cart-pole balance.

Importing this package starts no training and writes no files.
"""

from __future__ import annotations

from .policy import (
    HIDDEN_DIMS,
    OBS_CLIP,
    OBS_SCALE,
    POLICY_METHOD,
    PROTOCOL_REVISION,
    MLPPolicy,
    ScalarMLP,
    VerifiedPolicySnapshot,
    compute_inference_sha256,
    compute_weights_sha256,
    load_frozen_policy,
    load_policy_metadata,
    load_verified_policy_snapshot,
)
from .ppo import (
    DEFAULT_TRAINING_SEEDS,
    DEFAULT_WEIGHTS_DIR,
    PPOConfig,
    default_weight_path,
    train_ppo_seed,
)
from .reward import compute_reward

__all__ = [
    "DEFAULT_TRAINING_SEEDS",
    "DEFAULT_WEIGHTS_DIR",
    "HIDDEN_DIMS",
    "OBS_CLIP",
    "OBS_SCALE",
    "POLICY_METHOD",
    "PROTOCOL_REVISION",
    "MLPPolicy",
    "PPOConfig",
    "ScalarMLP",
    "VerifiedPolicySnapshot",
    "compute_inference_sha256",
    "compute_reward",
    "compute_weights_sha256",
    "default_weight_path",
    "load_frozen_policy",
    "load_policy_metadata",
    "load_verified_policy_snapshot",
    "train_ppo_seed",
]
