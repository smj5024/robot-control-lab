"""检查轻量推理、Gym 环境以及 PPO 与 SAC 的中断恢复。"""

import json
from dataclasses import asdict
from pathlib import Path
from typing import Any

import pytest

from robot_control_lab.core import Channel
from robot_control_lab.inference import Layout, digest, load_policy


def test_frozen_policy_checks_shape_and_digest(tmp_path: Path) -> None:
    """在 tmp_path (临时目录) 校验无训练依赖的推理和文件损坏检测。"""
    voltage = Channel("voltage", "V", -12.0, 12.0)
    layer = {"weight": [[1.0]], "bias": [0.0]}
    data = {
        "task": "test",
        "format": "sb3-tanh-v1",
        "method": "ppo",
        "seed": 11,
        "steps": 128,
        "selected_step": 128,
        "layout": asdict(Layout((voltage,), (), (voltage,))),
        "layers": [layer, layer, layer],
    }
    path = tmp_path / "policy.json"
    data["sha256"] = digest(data)
    path.write_text(json.dumps(data), encoding="utf-8")
    policy = load_policy(path)
    assert policy.act((0.0,), ()) == (0.0,)
    with pytest.raises(ValueError):
        policy.act((float("nan"),), ())
    data["seed"] = 22
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError, match="SHA-256"):
        load_policy(path)


@pytest.mark.parametrize("method", ["ppo", "sac"])
def test_actor_matches_sb3(method: str) -> None:
    """检查 method (算法名) 在两维执行器上的动作与 SB3 确定性推理一致。"""
    pytest.importorskip("stable_baselines3")
    from stable_baselines3.common.env_checker import check_env

    from robot_control_lab import training

    env = training.TrainingEnv("rover")
    check_env(env)
    model = training._build(method, env, 11)
    model.learn(total_timesteps=128)
    data = {
        "task": "rover",
        "format": "sb3-tanh-v1",
        "method": method,
        "seed": 11,
        "steps": 128,
        "selected_step": 128,
        "layout": asdict(env.layout),
        "layers": training._layers(model),
    }
    data["sha256"] = digest(data)
    policy = training.policy_from_data(data)
    state, _ = env.reset(seed=77)
    action, _ = model.predict(state, deterministic=True)
    expected = env.layout.decode(tuple(action))
    obs, target = env.simulator.reset()
    assert policy.act(obs, target) == pytest.approx(expected, abs=2e-5)


@pytest.mark.parametrize("method", ["ppo", "sac"])
def test_interrupted_training(
    method: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """用 method (算法名) 在 tmp_path (临时目录) 验证训练恢复。

    monkeypatch (pytest 补丁工具) 在完成首段后中断训练，返回值为空。
    """
    pytest.importorskip("stable_baselines3")
    from robot_control_lab import training

    original_save = training._save
    original_cases = training.build_cases

    def small_cases(task: str, split: str) -> tuple:
        """按 task、split (字符串) 取两个工况，返回缩小的测试样本元组。"""
        return original_cases(task, split)[:2]

    def interrupt(*args: Any) -> None:
        """将 args (位置参数元组) 传给保存函数，然后模拟程序退出。"""
        original_save(*args)
        raise InterruptedError

    monkeypatch.setattr(training, "build_cases", small_cases)
    options = ("motor", method, 11, 256)
    full = training.train(*options, tmp_path / "full")
    work = tmp_path / "partial"
    with monkeypatch.context() as patch:
        patch.setattr(training, "_save", interrupt)
        with pytest.raises(InterruptedError):
            training.train(*options, work)
    assert not list(work.glob("*.json"))
    with pytest.raises(ValueError, match="断点"):
        training.train("motor", method, 11, 384, work, resume=True)
    resumed = training.train(*options, work, resume=True)
    assert load_policy(full).sha256 == load_policy(resumed).sha256
    assert load_policy(resumed).steps == 256
    timestamp = resumed.stat().st_mtime_ns
    training.train(*options, work, resume=True)
    assert resumed.stat().st_mtime_ns == timestamp
    resumed.write_text("{}", encoding="utf-8")
    with pytest.raises(FileExistsError):
        training.train(*options, work, resume=True)
    with pytest.raises(FileExistsError):
        training.train(*options, work)
