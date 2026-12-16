"""覆盖中文调参、开发集隔离、约束、记录和恢复。"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

from robot_control_lab import tuning
from robot_control_lab.cases import Scenario, build_cases
from robot_control_lab.inference import digest
from robot_control_lab.models import defaults
from robot_control_lab.tuning import Intent, load_controller, parse_request, tune


def test_parse_request() -> None:
    """校验百分比增量、倍数和直接赋值的区别，返回 None。"""
    double = parse_request("把 LQR 的角度权重 Q 调大一倍", "cartpole", "lqr")
    assert double == Intent("explicit", "q_angle", 2)
    assert parse_request("q_angle=2", "rotor", "lqr") == Intent(
        "explicit", "q_angle", 2, False
    )
    assert parse_request("航向增益降低20％。", "rover", "pose") == Intent(
        "explicit", "k_heading", 0.8
    )
    assert parse_request("前视距离减半", "rover", "pursuit").value == 0.5
    for text in ("让它好一点", "平稳些也要跟紧", "LQR的Q翻倍", "ki调大3"):
        with pytest.raises(ValueError):
            parse_request(text, "motor", "pi")


def test_parse_goals() -> None:
    """检查用户常见意图的本地识别，返回 None。"""
    requests = {
        "跟拍时平稳一些，不要突然加速": "smooth",
        "跟紧一点": "track",
        "让小车回到目标位置快一点": "speed",
        "减少超调": "overshoot",
        "适当降低用力，允许响应慢一些": "effort",
        "抗扰更强": "disturbance",
    }
    for text, goal in requests.items():
        assert parse_request(text, "rover", "pose") == Intent(goal)


def test_limits() -> None:
    """验证跟踪误差不能逐轮累积放宽，检查稳定性和平稳性要求，返回 None。"""
    base = {
        "success": 21,
        "out_of_bounds": [20001],
        "rmse": 1,
        "jerk_rms": 1,
        "turn_rms": 1,
    }
    current = {**base, "rmse": 1.04, "jerk_rms": 0.9}
    passed = {**current, "rmse": 1.05, "jerk_rms": 0.8}
    assert not tuning._reject("smooth", base, current, passed)
    for change in (
        {"success": 20},
        {"out_of_bounds": [20001, 20002]},
        {"rmse": 1.051},
        {"turn_rms": 1.01},
        {"jerk_rms": 0.95},
    ):
        assert tuning._reject("smooth", base, current, {**passed, **change})
    assert tuning._reject("explicit", base, current, {**passed, "success": 20})


def test_parser_and_split_guards(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """在临时目录 tmp_path 用 monkeypatch 替换工况源，检查越权输入，返回 None。"""
    path = tmp_path / "rejected.json"
    for count in (0, 4):
        with pytest.raises(ValueError, match="最多三轮"):
            tune("rover", "pose", "跟紧", path, rounds=count)
    with pytest.raises(ValueError):
        tune("rover", "pose", "跟紧", path, params={"rmse_limit": 200})

    def invalid(text: str, task: str, method: str) -> Intent:
        """用三个字符串参数模拟错误参数名的解析器，返回 Intent。"""
        return Intent("explicit", "score", 2)

    with pytest.raises(ValueError, match="公开的控制参数"):
        tune("rover", "pose", "跟紧", path, parser=invalid)

    def wrong_split(task: str, split: str) -> tuple[Scenario, ...]:
        """输入任务名及分组名字符串，返回误标为正式集的占位工况。"""
        assert split == "dev"
        return (Scenario(task, 0, split="test"),)

    monkeypatch.setattr(tuning, "build_cases", wrong_split)
    with pytest.raises(ValueError, match="独立开发集"):
        tune("rover", "pose", "跟紧", path)
    assert not path.exists()


def test_candidate_failure_and_rollback(tmp_path: Path) -> None:
    """用 tmp_path (Path) 检查越界候选留档、可替换解析和默认值保持，返回 None。"""
    path = tmp_path / "large.json"

    def custom(text: str, task: str, method: str) -> Intent:
        """接收请求、任务与方法三个字符串，返回超范围调参 Intent。"""
        assert (text, task, method) == ("测试", "motor", "pi")
        return Intent("explicit", "kp", 10)

    data = tune("motor", "pi", "测试", path, parser=custom)
    assert data["selected"] == data["baseline"]
    assert len(data["attempts"]) == 1
    assert "允许范围" in data["attempts"][0]["failure"]
    assert "metrics" not in data["attempts"][0]
    assert tuning._read(path) == data
    assert data["selected"]["params"] == defaults("motor", "pi")


def test_explicit_change_and_restore(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """在 tmp_path (Path) 测试参数更新、CLI 恢复和校验，monkeypatch 改写命令行。"""
    path = tmp_path / "pi.json"
    backup = tmp_path / "original.json"
    data = tune("motor", "pi", "kp=0.37", path)
    assert len(data["attempts"]) == 1
    assert data["selected"]["params"]["kp"] == 0.37
    assert data["seeds"] == [case.seed for case in build_cases("motor", "dev")]
    assert defaults("motor", "pi")["kp"] == 0.36
    args = ["tuning", "--restore", str(path), "--out", str(backup)]
    monkeypatch.setattr(sys, "argv", args)
    tuning.main()
    assert tuning._read(backup)["selected"] == data["baseline"]
    before = load_controller(path, original=True).act((0.0, 0.0), (10.0,))
    assert before == load_controller(backup).act((0.0, 0.0), (10.0,))
    assert before != load_controller(path).act((0.0, 0.0), (10.0,))
    with pytest.raises(FileExistsError):
        tuning.main()
    raw = json.loads(path.read_text(encoding="utf-8"))
    raw["selected"]["params"]["kp"] += 0.01
    path.write_text(json.dumps(raw), encoding="utf-8")
    with pytest.raises(ValueError, match="校验失败"):
        load_controller(path)
    data["status"] = "running"
    tuning._save(path, data)
    with pytest.raises(ValueError, match="尚未结束"):
        load_controller(path)


def test_recorded_rover_trials(tmp_path: Path) -> None:
    """在 tmp_path (Path) 重跑小车调参，核对三轮九组候选与原结果，无返回值。"""
    path = tmp_path / "rover.json"
    tune("rover", "pose", "跟拍时平稳一些，不要突然加速", path, rounds=3)
    data = tuning._read(path)
    assert data["selected"]["params"] == pytest.approx(
        {"k_position": 2.0, "k_lateral": 13.248, "k_heading": 2.55}
    )
    assert data["selected"]["metrics"]["rmse"] == pytest.approx(0.03995500419734041)
    assert data["split"] == "dev"
    assert data["task"] == "rover"
    assert data["budget"] == {"rounds": 3, "per_round": 3}
    cases = build_cases("rover", "dev")
    assert data["cases_sha256"] == digest({"cases": [vars(c) for c in cases]})
    assert len(data["attempts"]) == 9
    base = data["baseline"]["metrics"]
    current = base
    for i in range(1, 4):
        rows = [row for row in data["attempts"] if row["round"] == i]
        assert len(rows) == 3
        assert all("picked" in row or "reason" in row for row in rows)
        assert sum(bool(row.get("picked")) for row in rows) <= 1
        for row in rows:
            if row.get("picked"):
                assert not tuning._reject("smooth", base, current, row["metrics"])
                current = row["metrics"]
    assert current == data["selected"]["metrics"]
    assert current["success"] == 24
    assert not current["out_of_bounds"]
    assert current["turn_rms"] < base["turn_rms"]
    assert current["jerk_rms"] < base["jerk_rms"]


def test_interrupted_trial(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在 tmp_path (Path) 用 monkeypatch 模拟控制器异常，验证记录，返回 None。"""
    path = tmp_path / "interrupted.json"
    evaluate = tuning._evaluate

    def interrupt(
        cases: tuple[Scenario, ...], method: str, params: tuning.Params
    ) -> tuning.Report:
        """用工况元组、算法名与参数字典执行原版，候选故意失败，返回指标字典。"""
        if params["kp"] < 0.36:
            raise RuntimeError("模拟求解失败")
        if params["ki"] < 3.0:
            raise KeyboardInterrupt
        return evaluate(cases, method, params)

    monkeypatch.setattr(tuning, "_evaluate", interrupt)
    with pytest.raises(KeyboardInterrupt):
        tune("motor", "pi", "平稳一点", path, rounds=1)
    partial = json.loads(path.read_text(encoding="utf-8"))
    assert partial["status"] == "running"
    assert partial["attempts"][0]["failure"] == "模拟求解失败"
    with pytest.raises(ValueError, match="尚未结束"):
        load_controller(path)
