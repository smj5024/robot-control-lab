"""按预先登记的训练预算和选模规则核对发布权重。"""

from pathlib import Path

import pytest

from controllers.rl import default_weight_path, load_policy_metadata


@pytest.mark.parametrize("seed", [11, 22, 33])
def test_published_checkpoint_follows_the_training_protocol(seed: int) -> None:
    """读取 seed (int) 对应的冻结检查点，逐项核对训练协议并返回 None。"""
    path: Path = default_weight_path(seed)
    model = load_policy_metadata(path)
    assert model["training_seed"] == seed
    training = model["training"]
    assert (training["total_updates"], training["steps_per_update"]) == (120, 1024)
    assert training["total_env_steps"] == 122_880

    history = training["history"]
    assert [row["update"] for row in history] == list(range(10, 121, 10))
    assert all(row["env_steps"] == row["update"] * 1024 for row in history)
    assert all(row["dev_episodes"] == 16 for row in history)

    selected = next(
        row for row in history if row["update"] == training["selected_update"]
    )
    best_score = max((row["dev_successes"], row["dev_mean_return"]) for row in history)
    assert (selected["dev_successes"], selected["dev_mean_return"]) == best_score
    for key, row in (
        ("selected_dev_summary", selected),
        ("final_dev_summary", history[-1]),
    ):
        summary = training[key]
        assert summary["episodes"] == 16
        assert summary["successes"] == row["dev_successes"]
        assert summary["mean_return"] == pytest.approx(
            row["dev_mean_return"], abs=0.00051
        )
    assert training["initial_dev_summary"]["episodes"] == 16
