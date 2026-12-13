"""世界模型的采样隔离、开环递推、物理复验和上游环境边界。"""

import json
from math import pi
from pathlib import Path

import pytest

pytest.importorskip("mujoco")
import numpy as np

from robot_control_lab.world_model import (
    DEVELOPMENT,
    HOLDOUT,
    TRAIN,
    VALIDATION,
    DreamerRover,
    LearnedRover,
    Trajectory,
    collect,
    fit,
    run,
    validate,
)


def test_sampling_and_limits() -> None:
    """验证固定种子、左右轮限幅、航向折返和训练域检查。"""
    first = collect(3101)
    assert first == collect(3101)
    assert len(first.actions) == 120
    assert all(abs(a) <= 18 for pair in first.actions for a in pair)
    assert first.states[0] != first.states[-1]
    model = fit((first,))
    state = (0.0, 0.0, pi - 0.001, 0.0, 0.0)
    result = model.advance(state, (-5.0, 5.0))
    assert -pi < result[2] < -2.9
    assert model.advance(state, (-20, 20)) == model.advance(state, (-18, 18))
    with pytest.raises(ValueError):
        model.advance(state, (float("nan"), 0.0))
    with pytest.raises(ValueError):
        model.advance(state, (1, 2), 0.1)
    with pytest.raises(ValueError):
        fit(())
    with pytest.raises(ValueError):
        LearnedRover(variant=HOLDOUT[0], weights=model.weights)
    with pytest.raises(ValueError):
        LearnedRover(slip=True, weights=model.weights)


def test_open_loop_windows() -> None:
    """中间观测故意偏离，验证预测不会逐拍重置或跨回合，角误差取最短弧。"""
    model = LearnedRover(weights=np.zeros((8, 5)))
    start = (0.0, 0.0, pi - 0.01, 0.0, 0.0)
    wrong = (1.0, 2.0, 0.0, 0.0, 0.0)
    end = (0.0, 0.0, -pi + 0.01, 0.0, 0.0)
    episode = Trajectory(1, (start, wrong, end), ((1.0, 1.0),) * 2)
    result = validate(model, (episode,), 2)
    assert result["position_rmse_m"] == 0.0
    assert result["yaw_rmse_rad"] == pytest.approx(0.02)
    for invalid in (0, 3):
        with pytest.raises(ValueError):
            validate(model, (episode, episode), invalid)


def test_physics_replay() -> None:
    """重跑完整实验，检查训练隔离、开发选参、等预算配对及记录的数值。"""
    assert set(TRAIN).isdisjoint(VALIDATION)
    assert set(DEVELOPMENT).isdisjoint(HOLDOUT)
    report = run()
    assert report["train_transitions"] == 1440
    assert report["validation_transitions"] == 480
    assert [row["windows"] for row in report["prediction"]] == [480, 96, 24]
    for row in report["prediction"]:
        assert row["position_rmse_m"] < row["stationary_position_rmse_m"]
    candidates = report["development_model"]
    for candidate in candidates:
        assert tuple(r["variant"] for r in candidate["episodes"]) == DEVELOPMENT
    best = min(candidates, key=lambda c: (-c["successes"], c["mean_position_rmse_m"]))
    paired = report["holdout_mujoco"]
    assert paired["selected"]["gain"] == best["gain"]
    assert paired["baseline"]["gain"] == 1.0
    saved = Path(__file__).parents[1] / "docs/results/world-model.json"
    expected = json.loads(saved.read_text(encoding="utf-8"))
    for label, row in paired.items():
        assert tuple(r["variant"] for r in row["episodes"]) == HOLDOUT
        assert row["steps"] == 480
        assert row["successes"] == 4
        if report["mujoco"] == expected["mujoco"]:
            recorded = expected["holdout_mujoco"][label]
            assert row["mean_position_rmse_m"] == pytest.approx(
                recorded["mean_position_rmse_m"], abs=5e-4
            )


def test_dreamer_rover() -> None:
    """直接检查上游动作字典、观测维数和限时截断，不加载 DreamerV3。"""
    env = DreamerRover("circle")
    initial = env.step({"reset": True})
    assert initial["is_first"] and initial["reward"] == 0
    assert initial["vector"].shape == (10,)
    assert initial["vector"].dtype == np.float32
    command = {"reset": False, "action": np.array([9.0, 9.0], dtype=np.float32)}
    for _ in range(120):
        obs = env.step(command)
    assert not obs["is_first"] and obs["is_last"] and not obs["is_terminal"]
    assert obs["vector"][0] > 2.0
    assert obs["reward"] < 0
    assert env.step(command)["is_first"]
    env.close()
