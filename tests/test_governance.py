"""新会话接手、独立审核和套餐提醒的回归检查。"""

import json
from pathlib import Path

import pytest

from harness.governance import (
    ROOT,
    check_docs,
    check_public,
    check_task,
    handoff,
    quota_events,
)


def task_example() -> dict:
    """返回一份虚构的本地任务字典，供交接与审批测试独立使用。"""
    return {
        "id": "test",
        "title": "复算",
        "scope": "小车",
        "status": "开发",
        "next": "复验",
        "recovery": "从已有配置复算",
        "base": "a" * 40,
        "verified": "b" * 40,
        "roles": {"owner": "甲", "developer": "乙", "reviewer": "丙"},
        "blockers": [],
        "checks": [{"command": "pytest", "result": "通过", "commit": "b" * 40}],
    }


def test_quota_windows(tmp_path: Path) -> None:
    """用临时目录 tmp_path 验证跨进程重复读取和新窗口提醒。"""
    db = tmp_path / "alerts.sqlite"
    assert quota_events(db, "codex", 1, 25) == [30]
    assert quota_events(db, "codex", 1, 10) == [15]
    assert quota_events(db, "codex", 1, 10) == []
    assert quota_events(db, "codex", 1, 4) == [5]
    assert quota_events(db, "codex", 2, 25) == [30]
    assert quota_events(db, "neon", 1, 25) == [30]


def test_handoff_review(tmp_path: Path) -> None:
    """在 tmp_path 保存任务并重新打开，拒绝未经复核的审批与自审。"""
    work = task_example()
    saved = tmp_path / "work.json"
    saved.write_text(json.dumps(work), encoding="utf-8")
    recovered = json.loads(saved.read_text(encoding="utf-8"))
    check_task(recovered)
    recovered["status"] = "用户确认"
    with pytest.raises(ValueError):
        check_task(recovered)
    recovered["review"] = dict(
        by=recovered["roles"]["developer"], commit=recovered["verified"], passed=True
    )
    with pytest.raises(ValueError):
        check_task(recovered)
    recovered["review"]["by"] = recovered["roles"]["reviewer"]
    check_task(recovered)
    recovered["status"] = "已合并"
    recovered.pop("approved", None)
    with pytest.raises(ValueError):
        check_task(recovered)


def test_missing_doc(tmp_path: Path) -> None:
    """检查临时源文件 tmp_path 中缺少说明的方法能否被发现。"""
    sample = tmp_path / "module.py"
    sample.write_text("class A:\n    def f(self): pass\n", encoding="utf-8")
    assert len(check_docs(sample)) == 2


def test_missing_role_and_invalid_percent(tmp_path: Path) -> None:
    """校验缺少负责人、布尔额度及无效数值，在临时目录内隔离数据库。"""
    task = task_example()
    del task["roles"]["owner"]
    with pytest.raises(ValueError):
        check_task(task)
    for value in (True, float("nan"), 101.0):
        with pytest.raises(ValueError):
            quota_events(tmp_path / "state.db", "weekly", 100, value)


def test_frozen_files(tmp_path: Path) -> None:
    """检查实际版本，并在临时目录 tmp_path 拒绝删空的策略清单。"""
    from harness.governance import check_frozen

    check_frozen(ROOT)
    ledger = tmp_path / "configs/weights-v2.2.json"
    ledger.parent.mkdir(parents=True)
    ledger.write_text('{"sha256_utf8_lf":{}}', encoding="utf8")
    with pytest.raises(ValueError, match="不完整"):
        check_frozen(tmp_path)


def test_minimal_handoff(tmp_path: Path) -> None:
    """在仅有交接摘要的临时目录 tmp_path 恢复，拒绝空的下一步。"""
    path = tmp_path / "PROJECT_STATUS.md"
    status = handoff(ROOT)
    path.write_text(status, encoding="utf8")
    assert handoff(tmp_path) == status
    path.write_text(status.partition("## 下一步")[0] + "## 下一步\n", encoding="utf8")
    with pytest.raises(ValueError, match="下一步"):
        handoff(tmp_path)


def test_private_index() -> None:
    """用暂存路径模拟强制添加，历史会话、任务和报告原始输出均不能入库。"""
    check_public(["docs/experiments/servo.md", "configs/servo-v1.json"])
    for path in (
        "docs/tasks/work.md",
        "docs/collaboration/a.md",
        "docs/results/z.png",
        "docs/experiments/train.json",
        "runs/summary.json",
        "private/log.md",
        "docs/Reviews/notes.md",
        "output/trace.jsonl",
    ):
        with pytest.raises(ValueError, match="记录|公开"):
            check_public([path])


def test_external_ledger(tmp_path: Path) -> None:
    """在临时目录 tmp_path 模拟给清单添加文档依赖，检查读取前已拒绝。"""
    from harness.governance import check_frozen

    configs = tmp_path / "configs"
    configs.mkdir()
    for name in ("weights-v2.2.json", "weights-v2.3.json"):
        source = json.loads((ROOT / "configs" / name).read_bytes())
        if "v2.2" in name:
            source["sha256_utf8_lf"] = {
                "docs/forbidden.md": "0" * 64,
                **source["sha256_utf8_lf"],
            }
        (configs / name).write_text(json.dumps(source), encoding="utf8")
    with pytest.raises(ValueError, match="冻结清单"):
        check_frozen(tmp_path)
