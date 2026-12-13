"""快速验证自建底盘。提供本地官方资源时另外检查三种机型。"""

import os
from pathlib import Path

import pytest

pytest.importorskip("mujoco")

from robot_control_lab.models import make_controller
from robot_control_lab.mujoco_lab import RoverSim
from robot_control_lab.mujoco_lab.assets import load_model
from robot_control_lab.mujoco_lab.benchmark import Trial, robot_episode, rover_episode
from robot_control_lab.mujoco_lab.robots import FlightPD, Gait, RobotSim


def test_wheel_axes_and_reset() -> None:
    """检查轮序、饱和、转向、非数和复位，测试不需联网。"""
    sim = RoverSim()
    first = sim.reset()
    with pytest.raises(ValueError):
        sim.step((2.0,))
    with pytest.raises(ValueError):
        sim.step((float("nan"), 3.0))
    assert sim.data.time == 0.0
    sim.step((120, -120))
    assert tuple(sim.data.ctrl) == (18.0, -18.0)
    assert sim.reset() == first
    for _ in range(20):
        obs = sim.step((8.0, 8.0))
    assert obs[0] > 0.30
    assert obs[3] == pytest.approx(0.4, abs=0.03)
    sim.reset()
    for _ in range(6):
        obs = sim.step((-6.0, 6.0))
    assert obs[2] > 0.40


@pytest.mark.parametrize("method", ["pursuit", "pose"])
def test_rover_transfer(method: str) -> None:
    """用 method (经典控制方法字符串) 检查圆轨迹和左轮衰减两种工况。"""
    for variant in (1, 5):
        policy = make_controller("rover", method)
        episode = rover_episode(policy, method, variant)
        assert episode["success"]
        assert episode["position_rmse_m"] < 0.15
        assert len(episode["trace"]) == 120


def test_offline_asset_validation(tmp_path: Path) -> None:
    """用 tmp_path (临时目录) 验证资源缺失和摘要不符都在编译前中止。"""
    with pytest.raises(FileNotFoundError):
        load_model("go1", tmp_path)
    model_dir = tmp_path / "unitree_go1"
    model_dir.mkdir()
    (model_dir / "go1.xml").write_bytes(b"<mujoco/>")
    with pytest.raises(ValueError, match="摘要"):
        load_model("go1", tmp_path)


@pytest.mark.parametrize("name", ["cf2", "go1", "g1"])
def test_official_models(name: str) -> None:
    """读取离线资源，用 name (机型名) 检查执行器映射、复位、站姿及运动。"""
    local = os.environ.get("RCL_MUJOCO_MODELS")
    if not local:
        pytest.skip("设置 RCL_MUJOCO_MODELS 后启用官方模型验收")
    model = load_model(name, Path(local))
    sim = RobotSim(model)
    first = sim.reset()
    with pytest.raises(ValueError):
        sim.step((0.0,))
    assert sim.reset() == first
    if name == "cf2":
        assert sim.names == ("body_thrust", "x_moment", "y_moment", "z_moment")
        assert FlightPD(model).act(first, first[:3])[0] == pytest.approx(0.26487)
    else:
        assert Gait(name, model).act(first, (0.0,)) == tuple(sim.data.ctrl)
    for moving in (False, True):
        row = robot_episode(model, Trial(name, moving, 1.0, "test", "baseline", 0))
        assert row["success"]
        assert not row["fell"]
        assert row["elapsed_s"] == pytest.approx(4.0)
        if name == "g1" and moving:
            contacts = {s["contacts"] for s in row["trace"]}
            assert ("left_ankle_roll_link",) in contacts
            assert ("right_ankle_roll_link",) in contacts


def test_feedback_search_budget() -> None:
    """检查随机探索可复现，三轮各执行三个训练回合和一个选模回合。"""
    from robot_control_lab.mujoco_lab.learning import search

    seen: list[tuple[str, int, float]] = []

    def evaluate(
        weights: tuple[float, ...], iteration: int, split: str
    ) -> tuple[bool, float]:
        """接收参数元组、轮次和数据分组，返回测试用的二次目标评分。"""
        cost = sum(x * x for x in weights)
        seen.append((split, iteration, cost))
        return False, cost

    first = search(22, evaluate)
    assert [row[0] for row in seen] == ["train", "train", "train", "dev"] * 3
    assert sum(x * x for x in first) <= seen[0][2]
    assert first == search(22, evaluate)
    assert first != search(33, evaluate)


@pytest.mark.parametrize("name", ["cf2", "go1", "g1"])
def test_residual_roundtrip(name: str, tmp_path: Path) -> None:
    """在 tmp_path 临时目录对 name 机型核对零残差、非零修正和摘要拒绝。"""
    import json

    from robot_control_lab.inference import digest
    from robot_control_lab.mujoco_lab.learning import REVISION, load_residual

    local = os.environ.get("RCL_MUJOCO_MODELS")
    if not local:
        pytest.skip("设置 RCL_MUJOCO_MODELS 后启用官方模型验收")
    model = load_model(name, Path(local))
    initial = RobotSim(model).reset()
    target = (0.08, -0.03, 0.4) if name == "cf2" else (1.0,)
    path = tmp_path / "policy.json"
    config = {
        "format": "residual-v1",
        "task": name,
        "menagerie": REVISION,
        "seed": 2026,
        "weights": [0.0] * 4,
    }
    path.write_text(json.dumps({**config, "sha256": digest(config)}), encoding="utf-8")
    policy = load_residual(path, model, name)
    baseline = policy.base.act(initial, target)
    assert policy.act(initial, target) == baseline

    config["weights"] = [1.0, 0.0, 0.0, 0.0]
    path.write_text(json.dumps({**config, "sha256": digest(config)}), encoding="utf-8")
    updated = load_residual(path, model, name).act(initial, target)
    assert updated != baseline
    path.write_text(json.dumps({**config, "sha256": "old"}), encoding="utf-8")
    with pytest.raises(ValueError, match="摘要"):
        load_residual(path, model, name)
