"""检查倒立摆冻结策略、保留工况隔离与逐拍复算。"""

import json
import sys
from dataclasses import replace
from math import radians
from pathlib import Path
from unittest.mock import Mock

import pytest

from robot_control_lab import __main__ as cli
from robot_control_lab import balance, study
from robot_control_lab.cases import Scenario, build_cases
from robot_control_lab.inference import digest
from robot_control_lab.simulation import Simulator


def test_reserved_cases() -> None:
    """核对保留组的六个新角度和随机种子，其他物理条件沿用原组。"""
    original = build_cases("cartpole", "test")
    reserved = balance.reserved_cases()
    assert len(reserved) == 24
    previous = {
        case.seed
        for split in ("train", "dev", "test")
        for case in build_cases("cartpole", split)
    }
    angles = (6, -6, 9, -9, 14, -14)
    for old, new in zip(original, reserved, strict=True):
        assert new.seed not in previous
        assert new == replace(old, seed=old.seed + 10000)
        plant = balance.UnseenCartPole(new.variant, new.scale)
        assert plant.initial == (0.0, 0.0, radians(angles[new.variant]), 0.0)
    with pytest.raises(ValueError):
        balance._plan(("motor",), True, balance.WEIGHTS)


def test_registry_and_symmetry() -> None:
    """检查六份新策略与旧策略并列登记，零点推力为零，镜像状态推力相反。"""
    plan, pool = balance._plan(("cartpole",), True, balance.WEIGHTS)
    specs = plan["tasks"]["cartpole"]["controllers"]
    assert len(specs) == 14
    assert {item["id"] for item in specs} == set(pool["cartpole"])
    assert len({item["sha256"] for item in specs[2:]}) == 12
    target = (0.0, 0.0)
    for method in ("ppo", "sac"):
        for seed in (11, 22, 33):
            name = f"{method}-{seed}"
            policy = balance.load_balance(method, seed)
            assert pool["cartpole"][name]() == policy
            assert pool["cartpole"]["v22-" + name]() != policy
            assert policy.act((0.0,) * 4, target) == (0.0,)
            right = policy.act((0.0, 0.0, 0.01, 0.0), target)[0]
            left = policy.act((0.0, 0.0, -0.01, 0.0), target)[0]
            assert 0 < right < 10
            assert right == pytest.approx(-left)


@pytest.mark.parametrize("method", ["ppo", "sac"])
def test_selected_results(method: str) -> None:
    """对算法名 method 的全部种子重算开发成功数，防止导出策略退化。"""
    cases = build_cases("cartpole", "dev")
    for seed in (11, 22, 33):
        policy = balance.load_balance(method, seed)
        path = balance.WEIGHTS / f"cartpole-{method}-{seed}.json"
        history = json.loads(path.read_bytes())["history"]
        expected = max(row["successes"] for row in history)
        actual = sum(
            study.episode(Simulator(case), policy, method)["status"] == "success"
            for case in cases
        )
        assert actual == expected > 0


@pytest.mark.parametrize("field", ["bias", "history", "selection", "rate", "seed"])
def test_changed_policy(tmp_path: Path, field: str) -> None:
    """在临时目录改动 field 指定的策略字段，重算摘要也不能绕过登记。"""
    name = "cartpole-sac-11.json"
    data = json.loads((balance.WEIGHTS / name).read_bytes())
    if field == "bias":
        data["layers"][-1]["bias"][0] = 0.01
    elif field == "history":
        data["history"].pop()
    elif field == "selection":
        data["selected_step"] = 2048 if data["selected_step"] != 2048 else 4096
    elif field == "rate":
        data["rate"] = "pilot"
    else:
        data["seed"] = 22
    payload = {k: v for k, v in data.items() if k not in ("sha256", "training_seconds")}
    data["sha256"] = digest(payload)
    (tmp_path / name).write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError):
        balance.load_balance("sac", 11, tmp_path)


def test_replay(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在临时目录用单个开发工况核对回放，重算文件摘要后仍能发现动作被改写。"""

    def dev_only(task: str, split: str) -> tuple[Scenario, ...]:
        """按任务名和分组名返回工况元组，正式入口仅返回第一条开发工况。"""
        if split == "test":
            return build_cases(task, "dev")[:1]
        return build_cases(task, split)

    monkeypatch.setattr(study, "build_cases", dev_only)
    out = tmp_path / "dev"
    summary = balance.evaluate(out, ("cartpole",))
    assert summary["count"] == 8
    assert balance.verify(out) == summary

    records = out / "episodes.jsonl"
    lines = records.read_text(encoding="utf-8").splitlines()
    first = json.loads(lines[0])
    assert first["seed"] == build_cases("cartpole", "dev")[0].seed
    first["trace"][0]["applied"][0] += 0.5
    lines[0] = study.encode(first)
    records.write_text("\n".join(lines) + "\n", encoding="utf-8")
    with pytest.raises(ValueError, match="摘要"):
        balance.verify(out)
    (out / "checksums.json").write_text(
        study.encode(study._hashes(out)), encoding="utf-8"
    )
    with pytest.raises(ValueError):
        balance.verify(out)


def test_verify_command(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在临时目录模拟两版清单，核对命令行复验入口，无需执行正式回合。"""
    legacy = Mock(return_value={"count": 0, "by_controller": []})
    current = Mock(return_value={"count": 0, "by_controller": []})
    monkeypatch.setattr(sys, "argv", ["lab", "verify", str(tmp_path)])
    monkeypatch.setattr(cli, "verify", legacy)
    monkeypatch.setattr(balance, "verify", current)
    manifest = tmp_path / "manifest.json"
    for version in ("lab-v2.2", balance.PROTOCOL):
        manifest.write_text(study.encode({"protocol": version}), encoding="utf-8")
        cli.main()
    legacy.assert_called_once_with(tmp_path, study.WEIGHTS)
    current.assert_called_once_with(tmp_path, balance.WEIGHTS)
    manifest.write_text('{"protocol":"unknown"}', encoding="utf-8")
    with pytest.raises(SystemExit) as exc:
        cli.main()
    assert exc.value.code == 2


def test_conflicting_options(monkeypatch: pytest.MonkeyPatch) -> None:
    """模拟命令行，确认旧权重和其他任务不能混入倒立摆保留组。"""
    monkeypatch.setattr(cli, "evaluate", None)
    monkeypatch.setattr(balance, "evaluate", None)
    base = ["lab", "compare", "--holdout", "--out", "unused"]
    for options in (["--legacy"], ["--weights", "old"], ["--task", "motor"]):
        monkeypatch.setattr(sys, "argv", base + options)
        with pytest.raises(SystemExit) as exc:
            cli.main()
        assert exc.value.code == 2
