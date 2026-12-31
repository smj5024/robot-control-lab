"""带噪声 MPC 开发与独立复验。冻结后只核对入选方案，不在复验批次重新排名。"""

from __future__ import annotations

import argparse
import json
from hashlib import sha256
from pathlib import Path

from .clean_study import digest, encode
from .noisy_mpc_cases import GROUPS, STATIC, baselines, schedule
from .noisy_mpc_runs import _record
from .noisy_mpc_schedule import PROFILES
from .noisy_mpc_score import compare
from .servo_tune import ROOT

CANDIDATES = (*STATIC, *PROFILES)
LOCK = ROOT / "configs/noisy-mpc-selected.json"
IDENTITY = "mpc-kf75-v1"
# 开发三轮实际入选结果，防止只改配置就换掉复验对象。
APPROVED = {"trade": "local"}


def sources() -> dict[str, str]:
    """无入参。核对原基线并返回影响新实验的源码和配置摘要。"""
    baselines.cache_clear()
    baselines()
    paths = (
        "configs/feedback-selected.json",
        "robot_control_lab/impact_filter.py",
        "robot_control_lab/mpc_schedule.py",
        "harness/noisy_mpc_cases.py",
        "harness/noisy_mpc_runs.py",
        "harness/noisy_mpc_schedule.py",
        "harness/noisy_mpc_score.py",
        "harness/noisy_mpc_study.py",
    )
    return {name: digest(ROOT / name) for name in paths}


def _pair(rows: list[dict], name: str, bootstrap: bool) -> dict:
    """按候选名 name 从 rows 取旧新配对，按 bootstrap 开关计算区间并返回判据。"""
    pair = [r for r in rows if r["method"] in ("mpc", name)]
    stats = compare(pair, ["mpc", name], list(GROUPS), bootstrap=bootstrap)
    safe = all(
        stats[g][name][key] <= stats[g]["mpc"][key]
        for g in GROUPS
        for key in ("failed", "error")
    )
    safe &= stats["pulse"][name]["recovered"] >= stats["pulse"]["mpc"]["recovered"]
    changes = []
    for group, key in (("both", "delta_n"), ("all", "delta_n"), ("all", "whole_n")):
        old = stats[group]["mpc"][key]
        new = stats[group][name][key]
        changes.append(new / old - 1 if old and new is not None else None)
    better = all(
        stats[g][name]["gain"] > stats[g][name]["loss"] for g in ("both", "all")
    )
    complete = None not in changes
    values = [v for v in changes if v is not None]
    maximum = max(values) if complete else None
    return {
        "safe": safe,
        "improved": better,
        "changes": changes,
        "strict": safe and maximum is not None and maximum <= 0,
        "trade": safe and maximum is not None and maximum <= 0.05,
        "stats": stats,
    }


def select(rows: list[dict]) -> tuple[dict[str, str], dict]:
    """仅对完整开发回合 rows 排序，返回各档入选方法名和配对统计。"""
    keys = {
        (group, case.seed, name)
        for group, case in schedule("dev")
        for name in ("mpc", *CANDIDATES)
    }
    received = {(r["group"], r["seed"], r["method"]) for r in rows}
    if (
        received != keys
        or len(rows) != len(keys)
        or any(r["split"] != "dev" for r in rows)
    ):
        raise ValueError("只能用完整、无重复的开发批次选参")

    scores = {n: _pair(rows, n, False) for n in CANDIDATES}

    def rank(name: str) -> tuple:
        """输入方法名 name，按预登记次序返回排序元组，最优方案排在最前。"""
        stats = scores[name]["stats"]
        return (
            not scores[name]["improved"],
            -stats["both"][name]["success"],
            -stats["all"][name]["success"],
            -stats["pulse"][name]["recovered"],
            stats["both"][name]["delta_n"],
        )

    result: dict[str, str] = {}
    for tier in ("strict", "trade"):
        eligible = [name for name in CANDIDATES if scores[name][tier]]
        if eligible:
            name = min(eligible, key=rank)
            if name not in result.values():
                result[tier] = name
    if not result:
        backups = [
            n
            for n in CANDIDATES
            if scores[n]["improved"]
            and scores[n]["safe"]
            and None not in scores[n]["changes"]
        ]
        if backups:
            result["diagnostic"] = min(backups, key=lambda n: max(scores[n]["changes"]))
    return result, scores


def frozen(files: dict[str, str]) -> dict[str, str]:
    """输入复验时的文件摘要 files。选参记录或输入不匹配则停止，否则返回方案。"""
    data = json.loads(LOCK.read_bytes())
    if data["id"] != IDENTITY or data["files"] != files or data["choices"] != APPROVED:
        raise ValueError("冻结输入或权重方案已变化，请核对开发清单")
    return data["choices"]


def run(out: Path, workers: int = 1, validation: bool = False) -> dict:
    """按进程数 workers 在新目录 out 执行开发或 validation 复验，返回摘要字典。"""
    files = sources()
    if validation:
        chosen = frozen(files)
        contenders = tuple(chosen.values())
        names = ("mpc", *contenders, "pid", "lqr")
        split = "validation"
    else:
        names = ("mpc", *CANDIDATES)
        split = "dev"
    rows = _record(out, workers, split, names)
    if validation:
        scores = {n: _pair(rows, n, True) for n in contenders}
    else:
        chosen, scores = select(rows)
    summary = compare(rows, list(names), list(GROUPS), bootstrap=validation)
    selection = dict(id=IDENTITY, files=files, choices=chosen)
    for name, data in (
        ("summary", summary),
        ("comparisons", scores),
        ("selection", selection),
    ):
        (out / (name + ".json")).write_text(encode(data), encoding="utf8")
    checks = {p.name: sha256(p.read_bytes()).hexdigest() for p in out.iterdir()}
    (out / "checksums.json").write_text(encode(checks), encoding="utf8")
    print(split, len(rows), chosen)
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--workers", default=1, type=int)
    parser.add_argument("--validation", action="store_true")
    cli = parser.parse_args()
    run(cli.out, cli.workers, cli.validation)
