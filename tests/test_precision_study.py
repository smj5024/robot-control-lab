"""倒立摆评测只跑开发组。保留组只检查登记值，不执行仿真。"""

from __future__ import annotations

import json
from dataclasses import replace
from math import radians
from pathlib import Path
from statistics import fmean

import pytest

from robot_control_lab import precision_study as ps
from robot_control_lab import study
from robot_control_lab.cases import GROUPS, build_cases
from robot_control_lab.core import Controller, Vector
from robot_control_lab.metrics import rms
from robot_control_lab.models import make_controller


def test_case_plan() -> None:
    """核实开发组无变化，保留组角度、物理条件及随机源独立登记。"""
    dev = ps.cases(False)
    assert tuple(c for c, _ in dev) == build_cases("cartpole", "dev")
    assert [a for _, a in dev] == [5, -5, 10, -10, 15, -15] * 4
    plan = ps.cases(True)
    assert len(plan) == len({c.seed for c, _ in plan}) == 48
    templates = build_cases("cartpole", "test")
    for i, group in enumerate(GROUPS):
        pairs = [(c, a) for c, a in plan if c.group == group]
        assert [a for _, a in pairs] == [4, -4, 7, -7, 8, -8, 11, -11, 12, -12, 13, -13]
        for j, (case, angle) in enumerate(pairs):
            assert case == replace(templates[6 * i + j % 6], seed=73000 + 100 * i + j)
            plant = ps.ReservedCartPole(case.variant, case.scale, angle_deg=angle)
            assert plant.initial == (0.0, 0.0, radians(angle), 0.0)


class Idle:
    """零推力测试策略。resets 记录重置次数，inputs 保存收到的逐拍观测。"""

    def __init__(self) -> None:
        """初始化回合计数与观测列表。"""
        self.resets = 0
        self.inputs: list[Vector] = []

    def reset(self) -> None:
        """累计回合重置次数。"""
        self.resets += 1

    def act(self, observation: Vector, target: Vector) -> Vector:
        """接收观测与目标元组，记录观测并返回固定 0 N。"""
        self.inputs.append(observation)
        return (0.0,)


class Shift:
    """测试估计器。将测量位置偏移 1 cm，用于检查控制器实际输入。"""

    def reset(self) -> None:
        """无内部状态，重置不影响测量。"""

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """根据测量及上一拍推力元组，返回位置偏移后的状态元组。"""
        return measurement[0] + 0.01, *measurement[1:]


def test_dev_replay(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """借助临时路径和替身执行开发组，检查重置、可见观测、失败计分和复算。"""
    idle = Idle()

    def make_pool() -> tuple[dict[str, Controller], str]:
        """返回真实 LQR 与预期越界的零推力策略、测试指纹。"""
        return {"lqr": make_controller("cartpole", "lqr"), "idle": idle}, "test"

    monkeypatch.setattr(ps, "_policies", make_pool)
    monkeypatch.setattr(ps, "_observer", Shift)
    out = tmp_path / "dev"
    summary = ps.run(out)
    assert summary["count"] == 48
    assert len(summary["by_controller"]) == 10
    assert idle.resets == 24
    assert idle.inputs[0] == (0.01, 0.0, radians(5), 0.0)
    row = next(
        r
        for r in summary["by_controller"]
        if r["group"] == "all" and r["controller"] == "idle"
    )
    assert row["out_of_bounds"] == row["failure"] == row["n"] == 24
    assert row["metric_counts"]["angle_rmse_rad"] == 24
    assert row["effort"] == row["slew"] == 0.0
    rows = [json.loads(s) for s in (out / "episodes.jsonl").read_bytes().splitlines()]
    traces = [r["trace"] for r in rows if r["controller_id"] == "idle"]
    for axis, key in ((0, "position_rmse_m"), (2, "angle_rmse_rad")):
        expected = fmean(rms(step["state_after"][axis] for step in t) for t in traces)
        assert row[key] == pytest.approx(expected)
    before = study._hashes(out)
    assert ps.run(out, verify=True) == summary
    assert study._hashes(out) == before
    with pytest.raises(FileExistsError):
        ps.run(out)


def test_tampering(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在临时路径用开发替身篡改各类记录，检查重算摘要后仍会拒绝。"""
    monkeypatch.setattr(ps, "_policies", lambda: ({"idle": Idle()}, "test"))
    monkeypatch.setattr(ps, "_observer", Shift)
    out = tmp_path / "dev"
    ps.run(out)

    def rehash() -> None:
        """重算文件摘要，模拟摘要和数据同时被修改。"""
        (out / "checksums.json").write_text(
            study.encode(study._hashes(out)), encoding="utf8"
        )

    path = out / "episodes.jsonl"
    raw = path.read_bytes()
    rows = [json.loads(s) for s in raw.splitlines()]
    rows[0]["trace"][0]["requested"] = [1.0]
    path.write_text("".join(study.encode(r) + "\n" for r in rows), encoding="utf8")
    with pytest.raises(ValueError, match="摘要"):
        ps.run(out, verify=True)
    rehash()
    with pytest.raises(ValueError, match="逐拍"):
        ps.run(out, verify=True)
    rows[0]["trace"][0]["inference_ns"] = -1
    path.write_text("".join(study.encode(r) + "\n" for r in rows), encoding="utf8")
    rehash()
    with pytest.raises(ValueError, match="耗时"):
        ps.run(out, verify=True)
    path.write_bytes(raw)
    (out / "summary.json").write_text("{}", encoding="utf8")
    rehash()
    with pytest.raises(ValueError, match="汇总"):
        ps.run(out, verify=True)
    monkeypatch.setattr(ps, "_policies", lambda: ({"idle": Idle()}, "changed"))
    with pytest.raises(ValueError, match="指纹"):
        ps.run(out, verify=True)
