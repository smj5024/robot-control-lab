"""实验归档、完整性和正式评测准入条件测试。"""

import hashlib
import json
import subprocess
import sys

import pytest

from harness.demo import _Counter, _TestPolicy, demo
from harness.runner import Case, StepInput
from harness.study import Controller, run_study, verify


def test_cli_round_trip_and_detect_edit(tmp_path):
    """在 tmp_path (Path) 启动命令行复跑，核对摘要和改写检测，返回 None。"""
    run = tmp_path / "demo"
    for args in (["demo", "--out", str(run)], ["verify", str(run)]):
        subprocess.run([sys.executable, "-m", "harness", *args], check=True)
    episodes = [
        json.loads(row) for row in (run / "episodes.jsonl").read_text().splitlines()
    ]
    assert len(episodes) == 6
    assert {e["status"] for e in episodes} == {"success", "failure", "timeout"}
    assert verify(run) == demo(tmp_path / "repeat")
    assert (run / "episodes.jsonl").read_bytes() == (
        tmp_path / "repeat/episodes.jsonl"
    ).read_bytes()
    with pytest.raises(FileExistsError):
        demo(run)
    (run / "summary.json").write_text("{}", encoding="utf-8")
    with pytest.raises(ValueError, match="checksum"):
        verify(run)
    checksums = json.loads((run / "checksums.json").read_text())
    checksums["summary.json"] = hashlib.sha256(b"{}").hexdigest()
    (run / "checksums.json").write_text(json.dumps(checksums))
    with pytest.raises(ValueError, match="recomputation"):
        verify(run)


def _design():
    """返回一套包含两枚训练种子及传统基线的合成试验配置字典。"""
    return {
        "purpose": "comparison",
        "protocol": {
            "id": "counter-test",
            "revision": "unit-test",
            "task": "reach a band",
            "observation": "value",
            "action": "delta",
            "termination": "threshold or horizon",
            "metrics": "fixture scores",
            "review": "synthetic test of the design check",
        },
        "benchmark_factory": _Counter,
        "controllers": [
            Controller("base", "traditional", "unit", None, lambda: _TestPolicy(-1)),
            Controller("rl-1", "rl", "unit-1", 1, lambda: _TestPolicy(-1), "fixture"),
            Controller("rl-2", "rl", "unit-2", 2, lambda: _TestPolicy(-1), "fixture"),
        ],
        "cases": [Case("test", 1, (1,), (StepInput((0,), (0,)),))],
        "development_cases": [("dev", 2)],
    }


def test_comparison_gate(tmp_path):
    """在 tmp_path (Path) 测试工况重叠、单种子和缺审查信息的拒绝路径，返回 None。"""
    settings = _design()
    summary = run_study(tmp_path / "ok", **settings)
    assert verify(tmp_path / "ok") == summary
    settings["development_cases"] = [("test", 1)]
    with pytest.raises(ValueError, match="overlap"):
        run_study(tmp_path / "overlap", **settings)
    settings = _design()
    settings["controllers"].pop()
    with pytest.raises(ValueError, match="multiple RL"):
        run_study(tmp_path / "one-seed", **settings)
    settings = _design()
    del settings["protocol"]["review"]
    with pytest.raises(ValueError, match="protocol"):
        run_study(tmp_path / "unreviewed", **settings)


def test_interrupted_run_is_incomplete(tmp_path):
    """在 tmp_path (Path) 模拟中断，检查缺少完成记录时校验失败，返回 None。"""

    def broken_benchmark():
        """模拟物理模型创建中断，直接抛出 RuntimeError。"""
        raise RuntimeError("fixture crash")

    settings = _design()
    settings["benchmark_factory"] = broken_benchmark
    run = tmp_path / "broken"
    with pytest.raises(RuntimeError, match="fixture crash"):
        run_study(run, **settings)
    with pytest.raises(FileNotFoundError):
        verify(run)


def test_recorded_limit_is_rechecked_independently_of_hashes(tmp_path):
    """在 tmp_path (Path) 核验即使重算摘要也能检测动作越界，返回 None。"""
    run = tmp_path / "run"
    demo(run)
    records = run / "episodes.jsonl"
    episodes = [json.loads(line) for line in records.read_text().splitlines()]
    episodes[0]["trace"][0]["applied_action"] = 1234
    records.write_text("".join(json.dumps(ep) + "\n" for ep in episodes))
    marker = run / "checksums.json"
    hashes = json.loads(marker.read_text())
    hashes["episodes.jsonl"] = hashlib.sha256(records.read_bytes()).hexdigest()
    marker.write_text(json.dumps(hashes))
    with pytest.raises(ValueError, match="actuator contract"):
        verify(run)
