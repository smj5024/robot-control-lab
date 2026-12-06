# Cart-Pole Upright Balance Benchmark Protocol (`benchmark-v1`)

> **Status**: Frozen prior to RL training and formal comparison evaluation.  
> **Scope**: Simulated nonlinear cart-pole upright balance only (no swing-up).  
> **Discipline**: All evaluation distributions, disturbance/noise schedules, reward definitions, RL architecture, training budget, and checkpoint selection rules below are fixed **before** running RL training or formal evaluation. No hyperparameters, rewards, or weights may be tuned after inspecting formal comparison results. RL is not required to outperform PID or LQR.

## 1. Protocol Identity & Compatibility

| Field | Frozen Value |
| --- | --- |
| Protocol ID | `cartpole-upright-comparison` |
| Protocol Revision | `benchmark-v1` |
| Task | Balance the inverted pendulum upright (`theta = 0 rad`) and regulate the cart to `x = 0 m` under actuator limits, sensor noise, and external force impulses. |
| Legacy Compatibility | Existing teaching commands (`python -m harness cartpole-lqr`, `python -m harness cartpole-pid-lqr`) and default `CartPole()` (`allow_disturbance=False`) remain unchanged and regression-tested. |
| Review Reference | Frozen in `docs/experiment-protocol.md` prior to seed `11 / 22 / 33` training and formal `run_study(purpose="comparison")` execution; subject to independent review by Architect Codex. |

## 2. Plant Dynamics, Disturbance Injection, Termination & Metrics

All controllers (existing `LQR`, existing `PID`, and all RL seeds) interact with the exact same nonlinear rigid-body cart-pole model (`CartPole(allow_disturbance=True)`):

- **Physical constants**: cart mass `M = 1.0 kg`, uniform pole mass `m = 0.1 kg`, pole half-length `l = 0.5 m` (full length `1.0 m`), pivot inertia `I = 4 m l^2 / 3`, gravity `g = 9.8 m/s^2`.
- **State & observation**: `(x, v, theta, omega)` in SI units `(m, m/s, rad, rad/s)`; positive `x` and positive force point right; positive `theta` leans right (clockwise) from upright.
- **Clocks & integrator**: control frequency `15 Hz` (`dt = 1/15 s`), physics integration `750 Hz` (`50` RK4 substeps per control interval, `physics_dt = 1/750 s`), horizon `6.0 s` (`90` control updates, `4500` physics steps).
- **Actuator limit & disturbance superposition**:
  1. The policy observes `s_obs = s_true + noise` (additive observation noise never alters true dynamics or scoring).
  2. The runner clips the policy's requested motor force to `applied_action = clip(requested_action, -10.0, +10.0) N`.
  3. During physics integration, any external horizontal impulse force `F_dist` (unit `N`, right positive) is added **after** motor clipping: `F_total = applied_action + F_dist`.
- **Termination & success**:
  - Immediate failure on the first physics substep where `|x| > 2.4 m` (`cart_out_of_bounds`) or `|theta| > pi/2 rad` (`pole_out_of_bounds`).
  - Four-dimensional stability band: `|x| <= 0.02 m`, `|v| <= 0.05 m/s`, `|theta| <= 1 deg`, `|omega| <= 5 deg/s`.
  - Success (`stable_at_horizon`): episode completes all `4500` physics steps (`6.0 s`) and ends with at least `375` consecutive physics steps (`0.5 s`) inside the stability band.
  - Reaching `6.0 s` without meeting the final `375`-step dwell is recorded as `timeout` (`step_limit`).
- **Metrics**:
  - `stability_rate`: successes divided by all registered episodes in the scenario (failures and timeouts remain in the denominator).
  - `tracking_error`: angle RMSE in `rad` over all completed physics steps (summarized over successful episodes, paired differences over mutually successful pairs).
  - `control_effort`: integral of squared **motor** force `integral(applied_action^2 dt)` in `N^2·s` over completed physics steps (**excludes** external disturbance force `F_dist`).
  - `recovery_time`: defined **only** for episodes that experience a non-zero external disturbance (`F_dist != 0`). After the disturbance pulse ends (`t_pulse_end`), count consecutive physics steps inside the four-dimensional stability band starting from `0`; on the first physics step where the post-pulse consecutive count reaches `375`, lock `recovery_time = t_confirm - t_pulse_end` (in seconds).
  - **Separate reporting of no-event vs unrecovered**: `summary.json` enables `report_recovery_events = true`, adding a `recovery_events` breakdown per `(scenario, controller_id)` with `no_event`, `disturbed_episodes`, `recovered`, `unrecovered`, and `unrecovered_rate = unrecovered / disturbed_episodes` (`null` when `disturbed_episodes == 0`).

## 3. Frozen Formal Evaluation Suite (24 Paired Cases)

Four scenario classes × 6 evaluation seeds (`1001..1006`) = **24 paired evaluation cases**. Every class is strictly left-right balanced (3 right/positive on odd seeds `1001, 1003, 1005`; 3 left/negative on even seeds `1002, 1004, 1006`) and varies initial state or disturbance amplitude within the class.

### 3.1 `small-tilt` (Small initial angle, no noise, no disturbance)
Initial state `(0.0, 0.0, radians(theta_deg), 0.0)`:

| Seed | `theta_deg` |
| --- | --- |
| `1001` | `+4.0°` |
| `1002` | `-4.0°` |
| `1003` | `+7.0°` |
| `1004` | `-7.0°` |
| `1005` | `+10.0°` |
| `1006` | `-10.0°` |

### 3.2 `large-tilt` (Larger initial angle, no noise, no disturbance)
Initial state `(0.0, 0.0, radians(theta_deg), 0.0)`:

| Seed | `theta_deg` |
| --- | --- |
| `1001` | `+16.0°` |
| `1002` | `-16.0°` |
| `1003` | `+20.0°` |
| `1004` | `-20.0°` |
| `1005` | `+24.0°` |
| `1006` | `-24.0°` |

### 3.3 `noisy-upright` (Near-upright with additive observation noise, no disturbance)
Additive 4D zero-mean Gaussian observation noise is pre-generated for all 90 control steps using a local `random.Random(seed)` so every controller experiences the exact same noise trajectory. Base standard deviations:
- `sigma_x = 0.004 m`
- `sigma_v = 0.015 m/s`
- `sigma_theta = radians(0.35)` (`0.35°`)
- `sigma_omega = radians(1.5)` (`1.5°/s`)

| Seed | Initial `(x_m, v_m_s, theta_deg, omega_deg_s)` | Noise Scale |
| --- | --- | --- |
| `1001` | `(+0.04, 0.0, +2.0°, 0.0)` | `0.75x` |
| `1002` | `(-0.04, 0.0, -2.0°, 0.0)` | `0.75x` |
| `1003` | `(-0.06, 0.0, +3.5°, 0.0)` | `1.00x` |
| `1004` | `(+0.06, 0.0, -3.5°, 0.0)` | `1.00x` |
| `1005` | `(+0.08, 0.0, +5.0°, 0.0)` | `1.25x` |
| `1006` | `(-0.08, 0.0, -5.0°, 0.0)` | `1.25x` |

### 3.4 `impulse-disturbance` (Upright rest with 3-step external force pulse from `t = 2.0 s`, no noise)
Initial state `(0.0, 0.0, 0.0, 0.0)`. External cart force `(F_dist,)` is applied during control steps `30, 31, 32` (`t in [2.0 s, 2.2 s]`, duration `0.2 s`, `t_pulse_end = 2.2 s`); all other 87 control steps have `disturbance = ()`.

| Seed | Pulse Force `F_dist` (`step = 30, 31, 32`) | Impulse (`N·s`) |
| --- | --- | --- |
| `1001` | `+3.0 N` | `+0.60` |
| `1002` | `-3.0 N` | `-0.60` |
| `1003` | `+4.5 N` | `+0.90` |
| `1004` | `-4.5 N` | `-0.90` |
| `1005` | `+6.0 N` | `+1.20` |
| `1006` | `-6.0 N` | `-1.20` |

## 4. Training / Development / Evaluation Isolation

### 4.1 Isolated Development Validation Cases (`development_cases`, 16 Cases)
Used strictly for checkpoint selection during RL training and explicitly registered in `run_study(purpose="comparison", development_cases=...)` to enforce non-overlap with the 24 formal cases:

- `dev-small-tilt` (`seeds 201..204`): `theta = +5.5°, -5.5°, +8.5°, -8.5°`
- `dev-large-tilt` (`seeds 201..204`): `theta = +14.0°, -14.0°, +19.0°, -19.0°`
- `dev-noisy-upright` (`seeds 201..204`): `(±0.05 m, 0, ±2.5°, 0)` and `(∓0.07 m, 0, ±4.0°, 0)` with `0.85x` and `1.15x` Gaussian observation noise generated from local `random.Random(seed)`
- `dev-impulse-disturbance` (`seeds 201..204`): upright rest with 3-step pulse at `step = 30, 31, 32` of `+3.5 N, -3.5 N, +5.25 N, -5.25 N`

### 4.2 Online RL Training Sampling Distribution
Each training rollout samples an independent initial condition and optional noise/disturbance using the training seed's local `random.Random(training_seed)` (never touching evaluation seeds `1001..1006` or evaluation scenarios):

- **30% small/moderate tilt**: `x ~ U(-0.25, 0.25) m`, `v ~ U(-0.25, 0.25) m/s`, `theta ~ U(-14°, +14°)`, `omega ~ U(-25°/s, +25°/s)`, no noise, no disturbance.
- **25% larger tilt**: `x ~ U(-0.15, 0.15) m`, `v ~ U(-0.15, 0.15) m/s`, `|theta| ~ U(12°, 25°)` with random sign `{-1, +1}`, `omega ~ U(-15°/s, +15°/s)`, no noise, no disturbance.
- **25% noisy near-upright**: `x ~ U(-0.15, 0.15) m`, `v ~ U(-0.10, 0.10) m/s`, `theta ~ U(-8°, +8°)`, `omega ~ U(-15°/s, +15°/s)`, additive Gaussian observation noise scaled by `U(0.5, 1.5)`.
- **20% random external impulse**: `x ~ U(-0.08, 0.08) m`, `v ~ U(-0.08, 0.08) m/s`, `theta ~ U(-4°, +4°)`, `omega ~ U(-10°/s, +10°/s)`, single pulse starting at `step ~ randint(15, 45)`, lasting `randint(2, 4)` steps, magnitude `|F_dist| ~ U(2.0, 6.5) N` with random sign.

## 5. Frozen RL Algorithm, Reward Function & Training Budget

### 5.1 Independence Guarantee (No Imitation or Traditional Initialization)
- Policy weights are initialized **solely** from the training seed's random number generator (Xavier-uniform hidden layers, small zero-mean uniform output layer `[-0.05, +0.05]`, zero biases).
- No PID gains, LQR gains, demonstrations, or behavioral cloning terms are used anywhere in initialization, reward, or optimization.

### 5.2 Algorithm & Architecture (`ppo-mlp-v1`)
- **Algorithm**: Pure-Python continuous-action **PPO-Clip** (Actor-Critic with Generalized Advantage Estimation, time-limit value bootstrapping, mini-batch shuffled epochs, Adam optimizer, global L2 gradient-norm clipping).
- **Observation normalization (frozen constants)**: `s_norm = clip(s_obs / scale, -5.0, 5.0)` with `scale = (1.0 m, 1.5 m/s, 0.5 rad, 1.5 rad/s)`.
- **Actor MLP**: `4 -> 16 (tanh) -> 16 (tanh) -> 1 (linear normalized force mean mu)`.
  - Training action: sample `u ~ Normal(mu, sigma^2)`, request `F_req = 10.0 * u` (clipped to `[-10.0, +10.0] N` by the environment).
  - Exploration schedule: linear annealing of `sigma` from `0.45` (`4.5 N`) at update `0` down to `0.06` (`0.6 N`) at the final update.
  - Frozen evaluation inference: deterministic mean `F_req = 10.0 * mu`, zero internal episode state, zero weight updates.
- **Critic MLP**: `4 -> 16 (tanh) -> 16 (tanh) -> 1 (linear state value V(s))`.

### 5.3 Per-Step Dense Physical Reward Function
At each control step `t` (ending at post-step true state `(x, v, theta, omega)`):

```text
p_coarse   = 0.35 * (x / 1.0)^2 + 0.08 * (v / 1.5)^2
           + 1.20 * (theta / 0.5)^2 + 0.12 * (omega / 1.5)^2
r_precise  = 0.80 * exp(-((x / 0.08)^2 + (v / 0.20)^2 + (theta / 0.05)^2 + (omega / 0.25)^2))
r_band     = 0.50 if in_4d_stable_band else 0.0
p_action   = 0.03 * (applied_action / 10.0)^2 + 0.005 * (requested_action / 10.0)^2
p_terminal = 15.0 if failed_out_of_bounds else 0.0

reward_t   = 1.0 + r_precise + r_band - p_coarse - p_action - p_terminal
```

### 5.4 Training Budget & Checkpoint Selection
- **Independent training seeds**: `11`, `22`, `33` (CPU, deterministic per seed).
- **Budget per seed**: `120` PPO updates × `1,024` control steps per update = **exact `122,880` control steps** (when a rollout reaches the remaining quota of an update, the segment is truncated at the exact quota and bootstrapped from the final observed critic value `V(s)`, while true out-of-bounds failures use zero bootstrap).
- **PPO hyperparameters**: `gamma = 0.99`, `gae_lambda = 0.95`, `clip_eps = 0.20`, `ppo_epochs = 4`, `minibatch_size = 128`, `adam_lr_actor = 3e-3 -> 3e-4` (linear decay), `adam_lr_critic = 5e-3 -> 5e-4` (linear decay), `max_grad_norm = 0.5`.
- **Checkpoint selection**: update `0` (untrained random weights) is evaluated once on the 16 isolated `development_cases` and saved as `initial_dev_summary` for reference only—it **never** participates in checkpoint selection. Selection evaluates the deterministic actor at updates `10, 20, ..., 120` on the 16 isolated `development_cases`, records `final_dev_summary` at update `120`, and freezes the candidate maximizing `(dev_success_count, dev_mean_return)` as `selected_dev_summary`.
- **Artifact storage & integrity binding**: frozen JSON weights saved under `controllers/rl/weights/ppo_cartpole_v1_seed{11,22,33}.json`. Every file binds the complete inference configuration (`method`, `protocol_revision`, `revision`, `training_seed`, `action_scale_n`, `observation_normalization.{fields,scale,clip}`, and `actor`) via `inference_sha256` in addition to `weights_sha256`. Evaluation reads and validates each snapshot once in memory (`load_verified_policy_snapshot`), records `file_sha256`, `inference_sha256`, and `weights_sha256` in `manifest.json`, and builds fresh policy instances from that verified in-memory snapshot.

## 6. Registered Controllers for Formal Comparison

| Controller ID | Family | Method | Revision | Training Seed |
| --- | --- | --- | --- | --- |
| `lqr` | `traditional` | `lqr` | `lesson-v1` | `null` |
| `pid` | `traditional` | `pid` | `cascade-v1` | `null` |
| `ppo-seed11` | `rl` | `ppo-mlp-v1` | `ppo-mlp-v1-seed11` | `11` |
| `ppo-seed22` | `rl` | `ppo-mlp-v1` | `ppo-mlp-v1-seed22` | `22` |
| `ppo-seed33` | `rl` | `ppo-mlp-v1` | `ppo-mlp-v1-seed33` | `33` |

## 7. Reproducible Commands

```powershell
# Re-train a single seed (or all three: --seeds 11 22 33)
python -m controllers.rl train --seed 11 --out controllers/rl/weights/ppo_cartpole_v1_seed11.json

# Run the frozen 24-case formal comparison study and verify checksums/recomputation
python -m harness cartpole-comparison --out runs/cartpole-comparison-v1
python -m harness verify runs/cartpole-comparison-v1

# Legacy teaching runs remain compatible
python -m harness cartpole-lqr --out runs/legacy-lqr
python -m harness cartpole-pid-lqr --out runs/legacy-pid-lqr

# Launch the trajectory replay UI (supports teaching PID/LQR and comparison JSONL)
python -m replay --episodes D:\workroom\robot_control_lab\runs\cartpole-pid-lqr-20261129\episodes.jsonl
```
