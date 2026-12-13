"""Go1 摆幅速度控制的纯计算检查与本地模型复验。"""

import os
from math import isfinite
from pathlib import Path

import pytest

pytest.importorskip("mujoco")

from robot_control_lab.mujoco_lab.speed import TARGETS, command, run


def test_speed_feedback() -> None:
    """检查速度低于目标时加大摆幅，超过目标时收小，前馈不读取速度误差。"""
    slow, integral = command(0.12, 0.05, 0.0, True)
    fast, _ = command(0.12, 0.20, 0.0, True)
    nominal, _ = command(0.12, 0.12, 0.0, False)
    assert slow > nominal > fast
    assert integral == pytest.approx(0.0007)
    assert command(0.12, 0.05, 0.0, False) == (nominal, 0.0)


def test_windup() -> None:
    """检查双向限幅时保持积分，并能反向解除饱和，拒绝非法读数。"""
    assert command(0.12, -1.0, 0.4, True) == (1.4, 0.4)
    assert command(0.12, 1.0, 0.0, True) == (0.2, 0.0)
    assert command(0.12, 0.13, 0.4, True)[1] < 0.4
    with pytest.raises(ValueError):
        command(0.12, float("nan"), 0.0, True)


def test_speed_mujoco() -> None:
    """使用已下载的 Go1 模型检查完整变速过程，无模型时跳过此项。"""
    local = os.environ.get("RCL_MUJOCO_MODELS")
    if not local:
        pytest.skip("需设置本地模型目录 RCL_MUJOCO_MODELS")
    trials = run(Path(local))["trials"]
    assert len(trials) == 4
    for row in trials:
        assert not row["fell"] and row["elapsed_s"] == 9.0
        assert isfinite(row["velocity_rmse_m_s"])
        stages = row["segments"]
        assert tuple(s["goal_m_s"] for s in stages) == TARGETS
        speeds = [s["last_second_m_s"] for s in stages]
        assert speeds[1] > max(speeds[0], speeds[2])
        if row["feedback"]:
            assert speeds == pytest.approx(TARGETS, abs=0.025)
