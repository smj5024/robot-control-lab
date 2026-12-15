"""倒立摆四维奖励、策略对称与训练中断恢复的回归测试。"""

from __future__ import annotations

import json
from math import log
from pathlib import Path

import pytest

pytest.importorskip("stable_baselines3")
pytest.importorskip("filelock")

import numpy as np

from controllers.traditional.lqr import LQR
from harness.benchmarks.cartpole import STABLE_LIMITS
from robot_control_lab import balance_training as balance
from robot_control_lab.cases import Scenario
from robot_control_lab.core import Vector
from robot_control_lab.inference import digest, load_policy, policy_from_data
from robot_control_lab.training import Model

ZERO = (0.0, 0.0, 0.0, 0.0)
TARGET = (0.0, 0.0)


def test_cost_uses_all_channels() -> None:
    """检查四个通道各偏离一个稳定带的代价等价，反向偏差不改变代价。"""
    assert balance.cost(ZERO) == 0
    for i, band in enumerate(STABLE_LIMITS):
        shifted = tuple(band if i == j else 0.0 for j in range(4))
        assert balance.cost(shifted) == pytest.approx(log(2) / 4)
        assert balance.cost(tuple(-v for v in shifted)) == balance.cost(shifted)
    assert balance.cost(STABLE_LIMITS) == pytest.approx(log(2))
    with pytest.raises(ValueError):
        balance.cost((0.0,))


def test_upright_reward_requires_centering() -> None:
    """用杆角相同、车位相差 4 cm 的两条静止轨迹检查逐拍奖励和终点判定。"""
    env = balance.BalanceEnv()
    env.cases = env.cases[:1]
    for x in (0.0, 0.04):
        env.reset(seed=11)
        env.simulator.state = (x, 0.0, 0.0, 0.0)
        count = env.simulator.plant.steps
        for step in range(count):
            _, reward, failed, truncated, info = env.step(np.zeros(1, np.float32))
            success = x == 0.0 and step == count - 1
            assert not failed and truncated == (step == count - 1)
            assert info["success"] == success
            expected = 2.0 - log(1 + (x / 0.02) ** 2) / 4
            assert reward == pytest.approx(expected + 4.0 * success)


def test_effort_and_failure() -> None:
    """检查实际越界会提前终止，并同时计算控制开销和失败罚分。"""
    env = balance.BalanceEnv()
    env.reset(seed=11)
    env.simulator.state = (2.399, 0.1, 0.0, 0.0)
    _, reward, failed, truncated, _ = env.step(np.array([0.5], dtype=np.float32))
    assert failed and not truncated
    loss = min(6.0, balance.cost(env.simulator.state))
    assert reward == pytest.approx(2.0 - loss - 0.05 * 0.5**2 - 25.0)


def _force(model: Model, env: balance.BalanceEnv, state: Vector) -> float:
    """输入 SB3 模型、环境与 SI 状态元组，返回确定性实际推力 (N)。"""
    obs = env._encode(state, TARGET)
    action, _ = model.predict(obs, deterministic=True)
    return env.layout.decode(tuple(map(float, action)))[0]


@pytest.mark.parametrize("method", ["ppo", "sac"])
@pytest.mark.parametrize("profile", balance.PROFILES)
def test_initial_symmetry(method: str, profile: str) -> None:
    """用 method (算法名) 和 profile (初值名) 检验零点、镜像和初始增益。"""
    env = balance.BalanceEnv()
    rate = "head" if method == "sac" else "medium"
    model = balance.build(method, env, 11, profile, rate)
    state: Vector = (0.03, -0.08, 0.04, 0.15)
    mirror = tuple(-v for v in state)
    assert _force(model, env, ZERO) == pytest.approx(0.0, abs=1e-6)
    assert _force(model, env, state) == pytest.approx(
        -_force(model, env, mirror), abs=2e-5
    )
    if profile == "random":
        return
    r_force = 0.03 if rate == "head" else 0.1
    gains = (
        (0.0, 0.0, 34.0, 8.0)
        if profile == "angle"
        else tuple(-k for k in LQR(r_force=r_force).gain)
    )
    for i, gain in enumerate(gains):
        state = tuple(1e-3 if j == i else 0.0 for j in range(4))
        assert _force(model, env, state) / 1e-3 == pytest.approx(gain, abs=0.002)


@pytest.mark.parametrize("method,rate", [("ppo", "medium"), ("sac", "head")])
def test_resume(
    method: str, rate: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """用 method、rate (算法与档位名) 在 tmp_path (临时目录) 比对完整与恢复训练。

    monkeypatch (pytest 工具) 限制开发集为一例，并在第一段已存档时中断。
    """
    cases = balance.build_cases
    save = balance.base._save
    select = balance.select
    checked = []

    def one_dev(task: str, split: str) -> tuple[Scenario, ...]:
        """输入任务和数据集名，返回完整训练池或单例开发集，拒绝测试集。"""
        assert task == "cartpole" and split in {"train", "dev"}
        pool = cases(task, split)
        return pool[:1] if split == "dev" else pool

    def interrupt(path: Path, model: Model, status: dict) -> None:
        """保存 path (Path)、模型及进度字典后模拟中断，无返回值。"""
        save(path, model, status)
        assert model.num_timesteps == 256
        raise InterruptedError

    def check_export(model: Model, status: dict, env: balance.BalanceEnv) -> None:
        """比对模型和冻结策略，对 status (进度字典) 和 env 执行原选模逻辑。"""
        assert status["config"]["rate"] == rate
        first, middle, output = balance.actor(model)
        for layer in (first, middle):
            assert layer.weight.requires_grad == (rate != "head")
        assert output.weight.requires_grad
        data = balance.snapshot(model, status["config"], env)
        frozen = policy_from_data({**data, "sha256": digest(data)})
        assert frozen.act(ZERO, TARGET) == (0.0,)
        state = (0.06, -0.12, 0.03, 0.07)
        mirror = tuple(-v for v in state)
        assert frozen.act(state, TARGET)[0] == pytest.approx(
            -frozen.act(mirror, TARGET)[0], abs=1e-10
        )
        for obs in (ZERO, state, mirror, (0.1, 0.0, 0.3, 0.0)):
            assert frozen.act(obs, TARGET)[0] == pytest.approx(
                _force(model, env, obs), abs=2e-5
            )
        select(model, status, env)
        checked.append(frozen.sha256)

    monkeypatch.setattr(balance, "build_cases", one_dev)
    monkeypatch.setattr(balance, "select", check_export)
    full = balance.train(method, 11, 1024, tmp_path / "full", "lqr", rate=rate)
    work = tmp_path / "partial"
    with monkeypatch.context() as patch:
        patch.setattr(balance.base, "_save", interrupt)
        with pytest.raises(InterruptedError):
            balance.train(method, 11, 1024, work, "lqr", rate=rate)
    assert not list(work.glob("*.json"))
    with pytest.raises(ValueError, match="断点"):
        balance.train(method, 11, 1024, work, "angle", resume=True, rate=rate)
    with pytest.raises(ValueError, match="断点"):
        balance.train(method, 11, 1024, work, "lqr", resume=True, rate="small")
    resumed = balance.train(method, 11, 1024, work, "lqr", resume=True, rate=rate)
    assert len(checked) == 8 and checked[:4] == checked[4:]
    assert load_policy(full).sha256 == load_policy(resumed).sha256
    history = json.loads(resumed.read_bytes())["history"]
    assert [r["step"] for r in history] == [256, 512, 768, 1024]
    assert all(r["successes"] in (0, 1) for r in history)
