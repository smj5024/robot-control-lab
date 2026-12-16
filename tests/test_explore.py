"""复算真实候选并检查搜索边界，测试不训练神经网络。"""

import json
from pathlib import Path

import pytest

from robot_control_lab import explore
from robot_control_lab.cases import Scenario
from robot_control_lab.inference import digest

POLICIES = Path(__file__).parent / "fixtures/motor-residual-policies.json"


@pytest.fixture(scope="module")
def replay_path(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """用 tmp_path_factory (pytest 临时目录工厂) 重建实验，返回记录路径 Path。"""
    # 只保留 5268769 中的三个网络输入，打分、选参和留出复验全部重新执行。
    policies = json.loads(POLICIES.read_bytes())

    def replay(spec: explore.Candidate, row: explore.Report) -> explore.Report:
        """按候选 spec 读取策略字典，在记录 row 中填入该策略的实际训练步数。"""
        policy = policies[spec.name]
        row["spent"] = policy["steps"]
        return policy

    path = tmp_path_factory.mktemp("explore") / "experiment.json"
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(explore, "_train", replay)
        explore.explore(path)
    return path


def test_recorded_experiment(replay_path: Path) -> None:
    """复算 replay_path (Path) 的三组候选，核对原工况、预算及误差，无返回值。"""
    record = explore.verify(replay_path)
    assert digest(record["protocol"]) == (
        "c312b4444be7946eefbb9f2232cf8a643d79393caa338576e1caafccc460d5e2"
    )
    assert record["baseline"]["rmse"] == pytest.approx(5.271494788035473, rel=1e-10)
    held = record["confirmation"]["baseline"]
    assert held["rmse"] == pytest.approx(9.768620203200763, rel=1e-10)
    assert [row["metrics"]["rmse"] for row in record["attempts"]] == pytest.approx(
        [5.288544078252916, 5.288277489487014, 5.276883279934806], rel=1e-10
    )
    assert record["spent"] == 3 * 512
    seeds = record["protocol"]["seeds"]
    assert len(set(seeds["train"] + seeds["selection"] + seeds["confirmation"])) == 48
    assert len(seeds["confirmation"]) == 8
    assert record["baseline"]["success"] == 16
    assert record["confirmation"]["baseline"]["success"] == 8
    assert record["frozen"] is None
    assert record["confirmation"]["accepted"] is None
    for row in record["attempts"]:
        assert row["spent"] == 512
        assert row["metrics"]["rmse"] >= record["baseline"]["rmse"]
        assert row["metrics"]["success"] == 16
        assert row["reason"] == "目标指标没有改善"


def test_failure_rollback(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """在 tmp_path (Path) 模拟训练失败，monkeypatch 替换训练器，核对回退。"""
    path = tmp_path / "failure.json"

    def fail(spec: explore.Candidate, row: explore.Report) -> explore.Report:
        """按 spec 名称制造失败，在记录 row 中计入 17 拍，始终抛出异常。"""
        row["spent"] = 17
        raise RuntimeError(spec.name)

    monkeypatch.setattr(explore, "_train", fail)
    record = explore.explore(path)
    assert record["spent"] == 51
    assert all("failure" in row for row in record["attempts"])
    assert explore.verify(path) == record
    current = explore.load_controller(path)
    original = explore.load_controller(path, original=True)
    assert current.act((10, 0), (20,)) == original.act((10, 0), (20,))
    with pytest.raises(FileExistsError):
        explore.explore(path)


def test_invalid_group(monkeypatch: pytest.MonkeyPatch) -> None:
    """用 monkeypatch 注入错误工况，检查开发集越界会被提前拒绝。"""
    original = explore.build_cases

    def wrong(task: str, split: str) -> tuple[Scenario, ...]:
        """根据任务及分组字符串生成带误标的开发工况元组。"""
        assert split in ("train", "dev")
        cases = original(task, split)
        if split == "dev":
            return (Scenario(task, 20000, split="test"), *cases[1:])
        return cases

    monkeypatch.setattr(explore, "build_cases", wrong)
    with pytest.raises(ValueError, match="分组"):
        explore._groups()


def test_tamper_and_rerank(tmp_path: Path, replay_path: Path) -> None:
    """复制 replay_path 到 tmp_path (均为 Path)，验证篡改分数会被拒绝。"""
    data = json.loads(replay_path.read_bytes())
    data.pop("sha256")
    data["attempts"][0]["metrics"]["rmse"] = 0.0
    data["sha256"] = digest(data)
    path = tmp_path / "tamper.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError, match="复算"):
        explore.verify(path)


def test_held_out_veto(monkeypatch: pytest.MonkeyPatch) -> None:
    """用 monkeypatch 模拟选参达标、复验退步，禁止再用复验集筛其他候选。"""
    baseline = {"success": 8, "rmse": 1.0, "out_of_bounds": []}
    winner = {"index": 0, "metrics": {**baseline, "rmse": 0.8}}
    runner = {"index": 1, "metrics": {**baseline, "rmse": 0.9}}
    data = {"baseline": baseline, "attempts": [winner, runner]}
    selected = explore._pick(data)
    assert selected == 0

    def score(cases: explore.Cases, row: explore.Report | None) -> explore.Report:
        """为 cases 中的入选记录 row 返回退步指标，原版返回基线字典。"""
        assert len(cases) == 8
        if row is None:
            return baseline
        assert row is winner
        return {**baseline, "rmse": 1.01}

    monkeypatch.setattr(explore, "_score", score)
    result = explore._confirm({**data, "frozen": selected}, explore._groups()[2])
    assert result["accepted"] is None
    assert result["reason"]
