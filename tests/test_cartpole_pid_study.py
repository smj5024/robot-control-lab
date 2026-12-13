"""验证两个控制器通过同一运行器复现原版 LQR 教学工况。"""

import json
import subprocess
import sys

from harness.cartpole_lqr import run_cartpole_lqr
from harness.study import verify


def read_episodes(directory):
    """逐行读取 directory (Path) 内的 JSONL 文件，返回回合字典列表。"""
    with (directory / "episodes.jsonl").open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def test_pid_and_lqr_share_cases_and_reproduce_the_single_controller_run(tmp_path):
    """在 tmp_path (Path) 比较单独 LQR 与 PID 配对记录，核对输入和轨迹后返回 None。"""
    paired = tmp_path / "pair"
    single = tmp_path / "lqr"
    subprocess.run(
        [sys.executable, "-m", "harness", "cartpole-pid-lqr", "--out", str(paired)],
        check=True,
    )
    run_cartpole_lqr(single)
    report = verify(paired)
    assert len(report["controller_comparisons"]) == 4
    assert len(report["by_controller"]) == 8
    for comparison in report["controller_comparisons"]:
        assert (
            comparison["baseline_id"],
            comparison["candidate_id"],
            comparison["pairs"],
        ) == (
            "lqr",
            "pid",
            1,
        )
    manifest = json.loads((paired / "manifest.json").read_text(encoding="utf-8"))
    reference_manifest = json.loads(
        (single / "manifest.json").read_text(encoding="utf-8")
    )
    assert manifest["cases"] == reference_manifest["cases"]
    assert manifest["protocol"]["model"] == reference_manifest["protocol"]["model"]
    assert (
        manifest["protocol"]["controllers"]["lqr"]
        == reference_manifest["protocol"]["controller"]
    )
    assert manifest["protocol"]["controllers"]["pid"]
    episodes = read_episodes(paired)
    assert [row for row in episodes if row["controller_id"] == "lqr"] == read_episodes(
        single
    )
    pid_rows = [row for row in episodes if row["controller_id"] == "pid"]
    assert [(row["scenario"], row["status"]) for row in pid_rows] == [
        ("tilt-05deg", "success"),
        ("tilt-15deg", "success"),
        ("tilt-30deg", "timeout"),
        ("tilt-45deg", "failure"),
    ]
    assert [
        sum(step["requested_action"] != step["applied_action"] for step in row["trace"])
        for row in pid_rows
    ] == [0, 1, 5, 11]
