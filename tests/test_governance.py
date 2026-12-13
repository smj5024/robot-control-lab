"""新会话接手、独立审核和套餐提醒的回归检查。"""

import json
from pathlib import Path

import pytest

from harness.governance import ROOT, check_docs, check_task, quota_events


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
    current = ROOT / "docs/tasks/phase1.json"
    work = json.loads(current.read_text(encoding="utf-8"))
    work.update(status="开发", review=None)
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
    task = json.loads((ROOT / "docs/tasks/phase1.json").read_text(encoding="utf-8"))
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
    ledger = tmp_path / "docs/decisions/weights-v2.2.json"
    ledger.parent.mkdir(parents=True)
    ledger.write_text('{"sha256_utf8_lf":{}}', encoding="utf8")
    with pytest.raises(ValueError, match="不完整"):
        check_frozen(tmp_path)
