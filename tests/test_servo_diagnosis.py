"""用合成轨迹检查旧回合诊断，不依赖个人归档或正式组重跑。"""

from pathlib import Path

import pytest

from harness.servo_cases import plan
from harness.servo_diagnosis import _diagnose, _first_hit, _read, _resets
from robot_control_lab.models.cartpole import CartPole
from robot_control_lab.study import _hashes, encode

_ZERO = (0.0,) * 4


def _still(step: int) -> dict:
    """用零基拍号 step 构造静止且无外力的一拍记录，返回字典。"""
    return {
        "step": step,
        "observation": _ZERO,
        "measurement": _ZERO,
        "target": [0, 0],
        "next_target": [0, 0],
        "requested": [0.0],
        "applied": [0.0],
        "pulse": 0.0,
        "state_after": _ZERO,
    }


def test_tail_boundary_and_first_hit() -> None:
    """构造末窗边界超速片段，确认用前态算力、用后态计分且首个超速点只记一次。"""
    plant = CartPole()
    trace = [_still(i) for i in range(plant.steps)]
    # 第 81 拍末正好是第 82 拍起点，本身不进末 8 拍统计。
    before = (-0.019, -0.06, 0.0, 0.0)
    trace[81]["state_after"] = before
    trace[82]["state_after"] = plant.advance(before, (0.0,), 0.0)
    trace[83]["state_after"] = (0.0, 0.06, 0.0, 0.0)
    trace[89]["state_after"] = (0.02, 0.05, 0.0, 0.0)
    row = {"trace": trace, "status": "timeout", "seed": 7}
    result = _diagnose(row, (0.0, 2.0, 0.0, 0.0))
    assert result["over_steps"] == {"v": 2, "x": 1}
    assert result["reset_steps"] == []
    hit = result["first_speed"]
    assert hit["step"] == 82
    assert hit["before_m_s"] == -0.06
    assert hit["request_error_n"]["v"] == pytest.approx(0.12)
    assert hit["shadow_after_m_s"]["v"] == hit["shadow_after_m_s"]["all"]
    assert hit["shadow_after_m_s"]["theta_omega"] == hit["after_m_s"]
    trace[81]["state_after"] = _ZERO
    with pytest.raises(ValueError, match="前态"):
        _diagnose(row, (0.0, 2.0, 0.0, 0.0))


def test_shadow_saturates_and_starts_from_record() -> None:
    """检查逐轴分解保留请求力，实际步进仍用各自限幅值且均从原始前态开始。"""
    plant = CartPole()
    before = (0.0, 0.21, 0.0, 0.0)
    step = _still(82)
    step.update(
        requested=[-22.0],
        applied=[-10.0],
        observation=(0.0, -0.22, 0.0, 0.0),
        state_after=plant.advance(before, (-10.0,), 0.0),
    )
    hit = _first_hit(before, step, (0.0, 100.0, 0.0, 0.0))
    assert hit["request_error_n"]["v"] == pytest.approx(-43.0)
    assert hit["true_feedback_n"] == 10.0
    assert hit["shadow_after_m_s"]["all"] == plant.advance(before, (10.0,), 0.0)[1]
    assert hit["shadow_after_m_s"]["theta_omega"] == step["state_after"][1]


def test_reset_is_not_initialization_or_zero_innovation() -> None:
    """首拍和零新息不计重置，第三拍的大偏差才需整组回退。"""
    trace = [_still(i) for i in range(3)]
    trace[2]["measurement"] = trace[2]["observation"] = (0.0, 0.1, 0.0, 0.0)
    assert _resets(trace) == [2]
    trace[2]["observation"] = _ZERO
    with pytest.raises(ValueError, match="观测"):
        _resets(trace)


def test_reject_incomplete_or_modified_archive(tmp_path: Path) -> None:
    """在临时目录 tmp_path 构造空记录和损坏摘要，均应拒绝诊断。"""
    winner = {"index": 8}
    info = {
        "protocol": "servo-v1",
        "split": "holdout",
        "observer": "CartObserver",
        "steps": 90,
        "hz": 15,
        "cases": [t.describe() for t in plan(holdout=True)],
        "selected": {"lqr": winner},
    }
    (tmp_path / "manifest.json").write_text(encode(info), encoding="utf8")
    (tmp_path / "summary.json").write_text("{}", encoding="utf8")
    records = tmp_path / "episodes.jsonl"
    records.write_text("", encoding="utf8")
    (tmp_path / "checksums.json").write_text(encode(_hashes(tmp_path)), encoding="utf8")
    with pytest.raises(ValueError, match="缺少"):
        _read(tmp_path, winner)
    records.write_text("{}", encoding="utf8")
    with pytest.raises(ValueError, match="摘要"):
        _read(tmp_path, winner)
