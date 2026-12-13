"""核对纯 Python PPO 的策略梯度、奖励、训练和冻结权重读取。"""

from __future__ import annotations

import json
import math
import random
from pathlib import Path

import pytest

from controllers.rl import (
    DEFAULT_TRAINING_SEEDS,
    MLPPolicy,
    PPOConfig,
    ScalarMLP,
    compute_reward,
    default_weight_path,
    load_frozen_policy,
    load_verified_policy_snapshot,
    train_ppo_seed,
)
from controllers.rl.__main__ import main as rl_cli_main
from controllers.rl.ppo import _norm_obs_dict
from controllers.traditional.lqr import LQR
from controllers.traditional.pid import PID
from harness.benchmarks.cartpole import FORCE_LIMIT


def test_scalar_mlp_analytical_gradients_match_central_finite_differences() -> None:
    """用中心差分检查网络解析梯度，返回 None。"""
    rng = random.Random(42)
    net = ScalarMLP.random_init(rng, h1=6, h2=5, output_bound=0.3)
    x = (0.35, -0.72, 0.41, -0.18)
    target = 0.65

    out, a1, a2 = net.forward_cache(x)
    grads = net.zero_grads()
    # 平方误差 L = 0.5 * (out - target)^2，因此 dL/dout = out - target。
    net.backward_accumulate(x, a1, a2, out - target, grads)

    base = net.flat_params()
    eps = 1e-6
    for idx in range(len(base)):
        plus = base.copy()
        minus = base.copy()
        plus[idx] += eps
        minus[idx] -= eps
        net.load_flat_params(plus)
        loss_p = 0.5 * (net.forward(x) - target) ** 2
        net.load_flat_params(minus)
        loss_m = 0.5 * (net.forward(x) - target) ** 2
        fd = (loss_p - loss_m) / (2.0 * eps)
        assert grads[idx] == pytest.approx(fd, abs=1e-6, rel=1e-5)


def test_reward_is_symmetric_and_penalizes_failure_and_error() -> None:
    """核对位置与角度翻转时奖励对称且误差和越界受罚，返回 None。"""
    upright = compute_reward(
        (0.0, 0.0, 0.0, 0.0), requested_action=0.0, applied_action=0.0, failed=False
    )
    tilted_pos = compute_reward(
        (0.1, 0.2, 0.2, 0.3), requested_action=4.0, applied_action=4.0, failed=False
    )
    tilted_neg = compute_reward(
        (-0.1, -0.2, -0.2, -0.3),
        requested_action=-4.0,
        applied_action=-4.0,
        failed=False,
    )
    failed = compute_reward(
        (2.41, 1.0, 0.5, 1.0), requested_action=10.0, applied_action=10.0, failed=True
    )
    assert tilted_pos == pytest.approx(tilted_neg, abs=1e-12)
    assert upright > tilted_pos > failed
    assert failed < -10.0


def test_ppo_training_respects_exact_step_budget_and_excludes_update_zero(
    tmp_path: Path,
) -> None:
    """在 tmp_path (Path) 检查步数预算精确匹配且第零轮不参选，返回 None。"""
    # 选用不能被 90 整除的采样预算，确保最后一段必须截断。
    cfg = PPOConfig(
        total_updates=4,
        steps_per_update=50,
        ppo_epochs=2,
        minibatch_size=25,
        eval_every=2,
    )
    payload = train_ppo_seed(11, config=cfg, output_path=tmp_path / "budget.json")
    training = payload["training"]
    assert (
        training["total_env_steps"] == cfg.total_updates * cfg.steps_per_update == 200
    )
    assert [row["env_steps"] for row in training["history"]] == [100, 200]
    assert [row["update"] for row in training["history"]] == [2, 4]
    assert training["selected_update"] in (2, 4)
    assert "initial_dev_summary" in training
    assert "final_dev_summary" in training
    assert "selected_dev_summary" in training


def test_ppo_training_is_deterministic_per_seed_and_frozen_loader_verifies_sha256(
    tmp_path: Path,
) -> None:
    """在 tmp_path (Path) 验证相同种子训练一致性与冻结摘要检查，返回 None。"""
    tiny = PPOConfig(
        total_updates=2,
        steps_per_update=64,
        ppo_epochs=2,
        minibatch_size=32,
        eval_every=2,
    )
    path_a = tmp_path / "seed11_a.json"
    path_b = tmp_path / "seed11_b.json"
    path_c = tmp_path / "seed22.json"

    payload_a = train_ppo_seed(11, config=tiny, output_path=path_a)
    payload_b = train_ppo_seed(11, config=tiny, output_path=path_b)
    payload_c = train_ppo_seed(22, config=tiny, output_path=path_c)

    assert payload_a["training"]["total_env_steps"] == 128
    assert payload_a["training"]["selected_update"] == 2
    assert payload_a["weights_sha256"] == payload_b["weights_sha256"]
    assert payload_a["actor"] == payload_b["actor"]
    assert payload_a["weights_sha256"] != payload_c["weights_sha256"]

    policy = load_frozen_policy(path_a)
    assert isinstance(policy, MLPPolicy)
    obs = {"x": 0.05, "v": -0.1, "theta": 0.12, "omega": -0.2}
    act1 = policy.act(obs)
    policy.reset()
    act2 = policy.act(obs)
    assert act1 == act2 and math.isfinite(act1)

    # 冻结权重或任何推理参数被修改时都应拒绝加载。
    base_payload = json.loads(path_a.read_text(encoding="utf-8"))
    mutations = [
        (
            "actor_bias",
            lambda d: d["actor"].__setitem__("b3", d["actor"]["b3"] + 0.123),
        ),
        ("action_scale_n", lambda d: d.__setitem__("action_scale_n", 20.0)),
        (
            "obs_scale",
            lambda d: d["observation_normalization"]["scale"].__setitem__(0, 2.0),
        ),
        (
            "obs_clip",
            lambda d: d["observation_normalization"].__setitem__("clip", 10.0),
        ),
        (
            "obs_fields_order",
            lambda d: d["observation_normalization"].__setitem__(
                "fields", ["theta", "omega", "x", "v"]
            ),
        ),
        ("training_seed", lambda d: d.__setitem__("training_seed", 99)),
        ("revision", lambda d: d.__setitem__("revision", "tampered-rev")),
        ("method", lambda d: d.__setitem__("method", "other-method")),
        ("missing_scale", lambda d: d.pop("action_scale_n")),
        ("missing_inference_sha", lambda d: d.pop("inference_sha256")),
    ]
    for label, mutate in mutations:
        mutated = json.loads(json.dumps(base_payload))
        mutate(mutated)
        tampered_path = tmp_path / f"tampered_{label}.json"
        tampered_path.write_text(json.dumps(mutated), encoding="utf-8")
        with pytest.raises(ValueError):
            load_frozen_policy(tampered_path)

    # 训练时的归一化及缩放应与冻结推理逐位一致。
    # 从内存构造策略实例，相互独立且无需重复读取磁盘。
    snapshot = load_verified_policy_snapshot(path_a)
    actor_copy = ScalarMLP.from_dict(base_payload["actor"])
    expected_force = FORCE_LIMIT * actor_copy.forward(_norm_obs_dict(obs))
    path_a.unlink()
    inst1 = snapshot.build()
    inst2 = snapshot.build()
    assert inst1 is not inst2
    assert inst1.act(obs) == expected_force
    assert inst2.act(obs) == expected_force


def test_rl_cli_rejects_out_without_single_seed() -> None:
    """检查输出单个文件时命令行要求唯一训练种子，返回 None。"""
    assert rl_cli_main(["train", "--seeds", "11", "22", "--out", "bad.json"]) == 1


def test_frozen_repository_weights_exist_are_distinct_and_independent_of_pid_lqr() -> (
    None
):
    """核对已发布策略互相独立，且未利用 PID 或 LQR 参数，返回 None。"""
    paths = [default_weight_path(seed) for seed in DEFAULT_TRAINING_SEEDS]
    if not all(path.is_file() for path in paths):
        pytest.skip("Frozen seed weights not yet generated.")

    digests: set[str] = set()
    probe_obs = [
        {"x": 0.0, "v": 0.0, "theta": 0.1, "omega": 0.0},
        {"x": 0.2, "v": -0.3, "theta": -0.15, "omega": 0.4},
        {"x": -0.1, "v": 0.1, "theta": 0.3, "omega": -0.5},
    ]
    lqr = LQR()
    pid = PID()
    lqr_actions = [lqr.act(o) for o in probe_obs]
    pid_actions = []
    for o in probe_obs:
        pid.reset()
        pid_actions.append(pid.act(o))

    for seed, path in zip(DEFAULT_TRAINING_SEEDS, paths, strict=True):
        snapshot = load_verified_policy_snapshot(path)
        assert snapshot.training_seed == seed
        training = snapshot.metadata["training"]
        assert training["total_env_steps"] == 120 * 1024
        assert training["selected_update"] in set(range(10, 121, 10))
        assert "initial_dev_summary" in training
        assert "final_dev_summary" in training
        assert "selected_dev_summary" in training

        policy = snapshot.build()
        assert policy.training_seed == seed
        digests.add(snapshot.inference_sha256)
        rl_actions = [policy.act(o) for o in probe_obs]
        assert all(math.isfinite(a) for a in rl_actions)
        assert any(
            abs(a - b) > 1e-3 for a, b in zip(rl_actions, lqr_actions, strict=True)
        )
        assert any(
            abs(a - b) > 1e-3 for a, b in zip(rl_actions, pid_actions, strict=True)
        )

    assert len(digests) == len(DEFAULT_TRAINING_SEEDS)
