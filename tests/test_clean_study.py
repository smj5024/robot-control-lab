"""验证无噪声实验隔离、配对口径及精简登记，测试无需历史数据。"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from harness.clean_cases import GROUPS, plan

pytest.importorskip("numpy")
pytest.importorskip("scipy")


def test_selection(tmp_path: Path) -> None:
    """传入临时目录 tmp_path，拒绝修改冻结参数或输入摘要后复验，返回 None。"""
    from harness.clean_study import FREEZE, inputs, locked

    _, chosen, files = inputs()
    assert chosen["pid"]["index"] == 2 and chosen["lqr"]["index"] == 8
    locked(FREEZE, files)
    with pytest.raises(ValueError):
        locked(FREEZE, dict(files, unexpected="extra"))
    saved = json.loads(FREEZE.read_bytes())
    saved["winner"]["params"]["q"][0] += 1
    altered = tmp_path / "changed.json"
    altered.write_text(json.dumps(saved), encoding="utf8")
    with pytest.raises(ValueError):
        locked(altered, files)


def test_forbid_validation_search(tmp_path: Path) -> None:
    """用 tmp_path 临时目录检查调参拒绝验证输入，返回 None。"""
    from harness.clean_study import inputs, search
    from harness.servo_tune import build

    cfg, chosen, _ = inputs()
    with pytest.raises(ValueError, match="开发组"):
        search(tmp_path, plan("validation", 1), cfg, build(chosen["lqr"]))


def test_paired_metrics() -> None:
    """无入参。失败计入成功率分母，代价只用三方共同成功轨迹，返回 None。"""
    from harness.clean_score import METRICS, paired

    results: dict = {m: [] for m in ("pid", "lqr", "mpc")}
    for m, rows in results.items():
        for g in GROUPS:
            for i in range(4):
                sample = dict(
                    group=g,
                    key=f"{g}-{i}",
                    block=i // 2,
                    status="success",
                    constrained=0,
                    fallbacks=0,
                    recovery_s=0.9,
                )
                if m == "pid" and i >= 2:
                    sample["status"] = "timeout"
                else:
                    sample.update(dict.fromkeys(METRICS, 1.0 if i < 2 else 9.0))
                rows.append(sample)
    boot = dict(samples=400, seed=10)
    angle = paired(results, boot)[1]
    assert angle["n"] == 4 and angle["common"] == 2
    assert angle["mpc"]["position_cm"] == 1
    assert angle["pid"]["timeout"] == 2 and angle["vs_pid"]["won"] == 2
    assert angle["vs_pid"]["ci_pp"] == [0, 100]
    results["lqr"].reverse()
    with pytest.raises(ValueError, match="配对"):
        paired(results, boot)
