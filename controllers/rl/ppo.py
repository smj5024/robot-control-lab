"""Pure-Python reward-driven PPO-Clip trainer for upright cart-pole balance.

Training runs entirely on CPU from random seed-controlled initialization with zero
imitation, cloning, or initialization from PID or LQR. Checkpoints are selected solely
on the isolated development validation set (`development_cases`).
"""

from __future__ import annotations

import json
import random
from collections.abc import Sequence
from dataclasses import dataclass
from math import exp, log, pi, radians, sqrt
from pathlib import Path
from typing import Any

from harness.benchmarks.cartpole import (
    CONTROL_HZ,
    DURATION_S,
    FORCE_LIMIT,
    DisturbedCartPole,
)
from harness.runner import Case, StepInput

from .policy import (
    HIDDEN_DIMS,
    OBS_CLIP,
    OBS_SCALE,
    POLICY_METHOD,
    PROTOCOL_REVISION,
    AdamOptimizer,
    MLPPolicy,
    ScalarMLP,
    compute_inference_sha256,
    compute_weights_sha256,
)
from .reward import compute_reward

DEFAULT_TRAINING_SEEDS: tuple[int, ...] = (11, 22, 33)
DEFAULT_WEIGHTS_DIR = Path(__file__).resolve().parent / "weights"

_BASE_NOISE_STD_SI: tuple[float, float, float, float] = (
    0.004,
    0.015,
    radians(0.35),
    radians(1.5),
)
_TOTAL_CONTROL_STEPS = CONTROL_HZ * DURATION_S
_HALF_LOG_2PI = 0.5 * log(2.0 * pi)


def default_weight_path(seed: int, *, weights_dir: Path | None = None) -> Path:
    """Return the versioned weight file path for a given training seed."""
    directory = DEFAULT_WEIGHTS_DIR if weights_dir is None else weights_dir
    return directory / f"ppo_cartpole_v1_seed{int(seed)}.json"


@dataclass(frozen=True)
class PPOConfig:
    """Frozen PPO hyperparameters documented in docs/experiment-protocol.md."""

    total_updates: int = 120
    steps_per_update: int = 1024
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_eps: float = 0.20
    ppo_epochs: int = 4
    minibatch_size: int = 128
    lr_actor_start: float = 3e-3
    lr_actor_end: float = 3e-4
    lr_critic_start: float = 5e-3
    lr_critic_end: float = 5e-4
    sigma_start: float = 0.45
    sigma_end: float = 0.06
    max_grad_norm: float = 0.5
    eval_every: int = 10


def _gaussian_log_prob(u: float, mu: float, sigma: float) -> float:
    diff = (u - mu) / sigma
    return -0.5 * diff * diff - log(sigma) - _HALF_LOG_2PI


def _sample_training_episode_spec(
    rng: random.Random,
) -> tuple[tuple[float, float, float, float], float, int, int, float]:
    """Sample an online training initial condition, noise scale, and optional pulse.

    Returns ``(initial_state, noise_scale, pulse_start, pulse_end, pulse_force_n)``.
    """
    draw = rng.random()
    if draw < 0.30:
        # Small/moderate tilt
        state = (
            rng.uniform(-0.25, 0.25),
            rng.uniform(-0.25, 0.25),
            radians(rng.uniform(-14.0, 14.0)),
            radians(rng.uniform(-25.0, 25.0)),
        )
        return state, 0.0, -1, -1, 0.0
    if draw < 0.55:
        # Larger tilt (left-right symmetric)
        sign = 1.0 if rng.random() < 0.5 else -1.0
        state = (
            rng.uniform(-0.15, 0.15),
            rng.uniform(-0.15, 0.15),
            radians(sign * rng.uniform(12.0, 25.0)),
            radians(rng.uniform(-15.0, 15.0)),
        )
        return state, 0.0, -1, -1, 0.0
    if draw < 0.80:
        # Near-upright with additive observation noise
        state = (
            rng.uniform(-0.15, 0.15),
            rng.uniform(-0.10, 0.10),
            radians(rng.uniform(-8.0, 8.0)),
            radians(rng.uniform(-15.0, 15.0)),
        )
        return state, rng.uniform(0.5, 1.5), -1, -1, 0.0
    # Upright / near-upright with random external horizontal impulse
    sign = 1.0 if rng.random() < 0.5 else -1.0
    start = rng.randint(15, 45)
    duration = rng.randint(2, 4)
    force_n = sign * rng.uniform(2.0, 6.5)
    state = (
        rng.uniform(-0.08, 0.08),
        rng.uniform(-0.08, 0.08),
        radians(rng.uniform(-4.0, 4.0)),
        radians(rng.uniform(-10.0, 10.0)),
    )
    return state, 0.0, start, start + duration, force_n


def _build_isolated_dev_cases() -> tuple[Case, ...]:
    """Construct the 16 isolated development validation cases (never touching 1001..1006)."""
    quiet = (StepInput(),) * _TOTAL_CONTROL_STEPS
    cases: list[Case] = []
    for seed, angle in ((201, 5.5), (202, -5.5), (203, 8.5), (204, -8.5)):
        cases.append(Case("dev-small-tilt", seed, (0.0, 0.0, radians(angle), 0.0), quiet))
    for seed, angle in ((201, 14.0), (202, -14.0), (203, 19.0), (204, -19.0)):
        cases.append(Case("dev-large-tilt", seed, (0.0, 0.0, radians(angle), 0.0), quiet))
    for seed, x_m, angle, scale in (
        (201, 0.05, 2.5, 0.85),
        (202, -0.05, -2.5, 0.85),
        (203, -0.07, 4.0, 1.15),
        (204, 0.07, -4.0, 1.15),
    ):
        rng = random.Random(seed)
        inputs = tuple(
            StepInput(noise=tuple(rng.gauss(0.0, s * scale) for s in _BASE_NOISE_STD_SI))
            for _ in range(_TOTAL_CONTROL_STEPS)
        )
        cases.append(Case("dev-noisy-upright", seed, (x_m, 0.0, radians(angle), 0.0), inputs))
    for seed, force_n in ((201, 3.5), (202, -3.5), (203, 5.25), (204, -5.25)):
        inputs = tuple(
            StepInput(disturbance=(force_n,) if 30 <= step < 33 else ())
            for step in range(_TOTAL_CONTROL_STEPS)
        )
        cases.append(Case("dev-impulse-disturbance", seed, (0.0, 0.0, 0.0, 0.0), inputs))
    return tuple(cases)


def evaluate_actor_on_cases(
    actor: ScalarMLP,
    cases: Sequence[Case],
) -> dict[str, float | int]:
    """Run deterministic evaluation of an actor MLP on a set of Cases."""
    policy = MLPPolicy(actor, training_seed=0, revision="eval-snapshot")
    env = DisturbedCartPole()
    successes = 0
    total_return = 0.0
    total_steps = 0

    for case in cases:
        env.reset(case.initial_state)
        policy.reset()
        ep_return = 0.0
        for step_input in case.inputs:
            if env.outcome() is not None:
                break
            obs = env.observe(step_input.noise)
            requested = policy.act(obs)
            applied = max(-FORCE_LIMIT, min(FORCE_LIMIT, requested))
            env.advance(applied, step_input.disturbance)
            outcome = env.outcome()
            failed = outcome is not None and outcome[0] == "failure"
            snap = env.snapshot()
            ep_return += compute_reward(
                (snap["x"], snap["v"], snap["theta"], snap["omega"]),
                requested_action=requested,
                applied_action=applied,
                failed=failed,
            )
            total_steps += 1
        final_outcome = env.outcome()
        if final_outcome is not None and final_outcome[0] == "success":
            successes += 1
        total_return += ep_return

    n = max(len(cases), 1)
    return {
        "episodes": len(cases),
        "successes": successes,
        "stability_rate": successes / n,
        "mean_return": total_return / n,
        "mean_steps": total_steps / n,
    }


def _norm_obs_dict(obs: dict[str, float]) -> tuple[float, float, float, float]:
    x = obs["x"] / OBS_SCALE[0]
    v = obs["v"] / OBS_SCALE[1]
    theta = obs["theta"] / OBS_SCALE[2]
    omega = obs["omega"] / OBS_SCALE[3]
    return (
        OBS_CLIP if x > OBS_CLIP else (-OBS_CLIP if x < -OBS_CLIP else x),
        OBS_CLIP if v > OBS_CLIP else (-OBS_CLIP if v < -OBS_CLIP else v),
        OBS_CLIP if theta > OBS_CLIP else (-OBS_CLIP if theta < -OBS_CLIP else theta),
        OBS_CLIP if omega > OBS_CLIP else (-OBS_CLIP if omega < -OBS_CLIP else omega),
    )


def train_ppo_seed(
    seed: int,
    *,
    config: PPOConfig | None = None,
    output_path: Path | None = None,
    verbose: bool = False,
) -> dict[str, Any]:
    """Train one independent PPO-Clip MLP policy from scratch on CPU and optionally freeze it.

    Returns a JSON-serializable payload containing the frozen actor weights, SHA-256
    digest, training configuration, and isolated development evaluation history.
    """
    cfg = PPOConfig() if config is None else config
    rng = random.Random(int(seed))
    actor = ScalarMLP.random_init(rng, output_bound=0.05)
    critic = ScalarMLP.random_init(rng, output_bound=0.10)
    actor_opt = AdamOptimizer(actor.param_count(), max_grad_norm=cfg.max_grad_norm)
    critic_opt = AdamOptimizer(critic.param_count(), max_grad_norm=cfg.max_grad_norm)

    env = DisturbedCartPole()
    dev_cases = _build_isolated_dev_cases()

    initial_dev = evaluate_actor_on_cases(actor, dev_cases)
    best_actor: ScalarMLP | None = None
    best_update = 0
    best_dev: dict[str, float | int] | None = None
    best_key: tuple[int, float] | None = None
    final_dev: dict[str, float | int] | None = None

    history: list[dict[str, Any]] = []
    total_env_steps = 0

    for update in range(1, cfg.total_updates + 1):
        frac = (update - 1) / max(cfg.total_updates - 1, 1)
        sigma = cfg.sigma_start + frac * (cfg.sigma_end - cfg.sigma_start)
        lr_actor = cfg.lr_actor_start + frac * (cfg.lr_actor_end - cfg.lr_actor_start)
        lr_critic = cfg.lr_critic_start + frac * (cfg.lr_critic_end - cfg.lr_critic_start)

        batch_obs: list[tuple[float, float, float, float]] = []
        batch_u: list[float] = []
        batch_logp: list[float] = []
        batch_adv: list[float] = []
        batch_ret: list[float] = []
        episode_returns: list[float] = []

        while len(batch_obs) < cfg.steps_per_update:
            remaining = cfg.steps_per_update - len(batch_obs)
            max_steps = min(_TOTAL_CONTROL_STEPS, remaining)
            init_state, noise_scale, p_start, p_end, p_force = _sample_training_episode_spec(
                rng
            )
            env.reset(init_state)

            ep_obs: list[tuple[float, float, float, float]] = []
            ep_u: list[float] = []
            ep_logp: list[float] = []
            ep_rew: list[float] = []
            ep_val: list[float] = []
            failed = False

            for step_idx in range(max_steps):
                noise = (
                    tuple(rng.gauss(0.0, s * noise_scale) for s in _BASE_NOISE_STD_SI)
                    if noise_scale > 0.0
                    else ()
                )
                obs_raw = env.observe(noise)
                obs_norm = _norm_obs_dict(obs_raw)
                mu = actor.forward(obs_norm)
                val = critic.forward(obs_norm)
                u = rng.gauss(mu, sigma)
                logp = _gaussian_log_prob(u, mu, sigma)

                requested = FORCE_LIMIT * u
                applied = max(-FORCE_LIMIT, min(FORCE_LIMIT, requested))
                disturbance = (p_force,) if p_start <= step_idx < p_end else ()
                env.advance(applied, disturbance)

                outcome = env.outcome()
                failed = outcome is not None and outcome[0] == "failure"
                snap = env.snapshot()
                reward = compute_reward(
                    (snap["x"], snap["v"], snap["theta"], snap["omega"]),
                    requested_action=requested,
                    applied_action=applied,
                    failed=failed,
                )

                ep_obs.append(obs_norm)
                ep_u.append(u)
                ep_logp.append(logp)
                ep_rew.append(reward)
                ep_val.append(val)
                total_env_steps += 1

                if outcome is not None:
                    break

            # Quota truncation or horizon limit bootstraps from final observed V(s);
            # true out-of-bounds failure terminates with zero bootstrap value.
            if failed:
                next_value = 0.0
            else:
                final_noise = (
                    tuple(rng.gauss(0.0, s * noise_scale) for s in _BASE_NOISE_STD_SI)
                    if noise_scale > 0.0
                    else ()
                )
                next_value = critic.forward(_norm_obs_dict(env.observe(final_noise)))

            ep_len = len(ep_rew)
            ep_adv = [0.0] * ep_len
            gae = 0.0
            for t in range(ep_len - 1, -1, -1):
                v_next = next_value if t == ep_len - 1 else ep_val[t + 1]
                delta = ep_rew[t] + cfg.gamma * v_next - ep_val[t]
                gae = delta + cfg.gamma * cfg.gae_lambda * gae
                ep_adv[t] = gae

            episode_returns.append(sum(ep_rew))
            batch_obs.extend(ep_obs)
            batch_u.extend(ep_u)
            batch_logp.extend(ep_logp)
            batch_adv.extend(ep_adv)
            batch_ret.extend(ep_adv[t] + ep_val[t] for t in range(ep_len))

        n_samples = len(batch_obs)
        adv_mean = sum(batch_adv) / n_samples
        adv_var = sum((a - adv_mean) ** 2 for a in batch_adv) / n_samples
        adv_inv_std = 1.0 / (sqrt(adv_var) + 1e-8)
        norm_adv = [(a - adv_mean) * adv_inv_std for a in batch_adv]

        indices = list(range(n_samples))
        inv_sigma_sq = 1.0 / (sigma * sigma)
        lo_ratio = 1.0 - cfg.clip_eps
        hi_ratio = 1.0 + cfg.clip_eps

        for _ in range(cfg.ppo_epochs):
            rng.shuffle(indices)
            for start in range(0, n_samples, cfg.minibatch_size):
                mb = indices[start : start + cfg.minibatch_size]
                mb_len = len(mb)
                inv_mb = 1.0 / mb_len
                actor_grads = actor.zero_grads()
                critic_grads = critic.zero_grads()

                for idx in mb:
                    s = batch_obs[idx]
                    u = batch_u[idx]
                    old_logp = batch_logp[idx]
                    adv = norm_adv[idx]
                    target_v = batch_ret[idx]

                    mu, a1, a2 = actor.forward_cache(s)
                    new_logp = _gaussian_log_prob(u, mu, sigma)
                    log_ratio = max(-20.0, min(20.0, new_logp - old_logp))
                    ratio = exp(log_ratio)

                    unclipped_active = (adv >= 0.0 and ratio <= hi_ratio) or (
                        adv < 0.0 and ratio >= lo_ratio
                    )
                    if unclipped_active:
                        d_loss_d_mu = -ratio * adv * (u - mu) * inv_sigma_sq * inv_mb
                        actor.backward_accumulate(s, a1, a2, d_loss_d_mu, actor_grads)

                    v_pred, c1, c2 = critic.forward_cache(s)
                    d_loss_d_v = (v_pred - target_v) * inv_mb
                    critic.backward_accumulate(s, c1, c2, d_loss_d_v, critic_grads)

                actor_opt.step(actor, actor_grads, lr_actor)
                critic_opt.step(critic, critic_grads, lr_critic)

        if update % cfg.eval_every == 0 or update == cfg.total_updates:
            dev_stats = evaluate_actor_on_cases(actor, dev_cases)
            if update == cfg.total_updates:
                final_dev = dev_stats
            candidate_key = (int(dev_stats["successes"]), float(dev_stats["mean_return"]))
            if best_key is None or candidate_key > best_key:
                best_key = candidate_key
                best_actor = actor.copy()
                best_update = update
                best_dev = dev_stats
            train_mean_ret = sum(episode_returns) / max(len(episode_returns), 1)
            entry = {
                "update": update,
                "env_steps": total_env_steps,
                "sigma": round(sigma, 4),
                "train_mean_return": round(train_mean_ret, 3),
                "dev_successes": int(dev_stats["successes"]),
                "dev_episodes": int(dev_stats["episodes"]),
                "dev_mean_return": round(float(dev_stats["mean_return"]), 3),
            }
            history.append(entry)
            if verbose:
                assert best_dev is not None
                print(
                    f"[seed={seed}] update {update:3d}/{cfg.total_updates} "
                    f"steps={total_env_steps:6d} train_ret={train_mean_ret:7.2f} "
                    f"dev={dev_stats['successes']:2d}/{dev_stats['episodes']} "
                    f"dev_ret={dev_stats['mean_return']:7.2f} "
                    f"(best@{best_update}: {best_dev['successes']}/{best_dev['episodes']})"
                )

    assert best_actor is not None and best_dev is not None and final_dev is not None
    actor_dict = best_actor.to_dict()
    payload: dict[str, Any] = {
        "schema_version": 1,
        "method": POLICY_METHOD,
        "protocol_revision": PROTOCOL_REVISION,
        "revision": f"{POLICY_METHOD}-seed{int(seed)}",
        "training_seed": int(seed),
        "action_scale_n": FORCE_LIMIT,
        "observation_normalization": {
            "fields": ["x", "v", "theta", "omega"],
            "scale": list(OBS_SCALE),
            "clip": OBS_CLIP,
        },
        "architecture": {
            "type": "mlp",
            "activation": "tanh",
            "input_dim": 4,
            "hidden_dims": list(HIDDEN_DIMS),
            "output_dim": 1,
            "output_activation": "linear_mean_clipped_by_runner",
        },
        "initialization": "random_seed_xavier_uniform_no_pid_lqr_imitation",
        "training": {
            "algorithm": "PPO-Clip (continuous Gaussian actor-critic, GAE, Adam)",
            "total_updates": cfg.total_updates,
            "steps_per_update": cfg.steps_per_update,
            "total_env_steps": total_env_steps,
            "selected_update": best_update,
            "initial_dev_summary": initial_dev,
            "final_dev_summary": final_dev,
            "selected_dev_summary": best_dev,
            "history": history,
        },
        "weights_sha256": compute_weights_sha256(actor_dict),
        "actor": actor_dict,
    }
    payload["inference_sha256"] = compute_inference_sha256(payload)

    if output_path is not None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
    return payload


def train_seed_job(args: tuple[int, Path, bool]) -> tuple[int, str, int, int, float]:
    """Top-level picklable worker entry for parallel multi-seed CPU training."""
    seed, output_path, verbose = args
    payload = train_ppo_seed(seed, output_path=output_path, verbose=verbose)
    dev = payload["training"]["selected_dev_summary"]
    return (
        seed,
        str(payload["weights_sha256"]),
        int(dev["successes"]),
        int(dev["episodes"]),
        float(dev["mean_return"]),
    )
