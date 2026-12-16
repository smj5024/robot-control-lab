"""servo-v1 评测入口。开发组可随时跑，正式组要求先登记独立预审。"""

from __future__ import annotations

import argparse
import json
import platform
import re
import subprocess
from collections.abc import Iterator
from hashlib import sha256
from pathlib import Path

import numpy as np
import scipy

from robot_control_lab import precision, study
from robot_control_lab.core import Controller
from robot_control_lab.precision_study import _check
from robot_control_lab.regulators import MatrixLQR
from robot_control_lab.study import encode

from .servo_cases import Trial, plan
from .servo_score import points, summarize
from .servo_tune import DEV, METHODS, ROOT, build, load, sources

APPROVAL = ROOT / "configs/servo-approval.json"


def frozen() -> dict[str, str]:
    """返回本轮正式评测依赖文件的摘要映射，包含配置、规则和权重。"""
    names = [
        DEV.relative_to(ROOT).as_posix(),
        "harness/servo_study.py",
        "robot_control_lab/core.py",
        "robot_control_lab/balance.py",
        "robot_control_lab/inference.py",
        *[
            f"robot_control_lab/balance_weights/cartpole-{m}-{s}.json"
            for m in ("ppo", "sac")
            for s in study.SEEDS
        ],
    ]
    return sources() | {
        name: sha256((ROOT / name).read_text(encoding="utf8").encode()).hexdigest()
        for name in names
    }


def authorize(review: dict, files: dict[str, str]) -> str:
    """核验独立预审记录 review 和冻结文件摘要 files，返回已审提交全长值。"""
    commit = review.get("commit", "")
    if (
        review.get("by") != "Antigravity"
        or review.get("passed") is not True
        or not re.fullmatch("[0-9a-f]{40}", commit)
        or not review.get("summary")
    ):
        raise ValueError("保留组需要对应提交的 Antigravity 预审记录")
    subprocess.run(
        ["git", "merge-base", "--is-ancestor", commit, "HEAD"], check=True, cwd=ROOT
    )
    for name, expected in files.items():
        body = subprocess.check_output(["git", "show", f"{commit}:{name}"], cwd=ROOT)
        if sha256(body.replace(b"\r\n", b"\n")).hexdigest() != expected:
            raise ValueError(f"预审之后有变动，须重新复核 {name}")
    return commit


def roster(selected: dict) -> dict[str, Controller]:
    """由冻结参数字典 selected 构建完整策略集，分开报告原版与重新整定版本。"""
    pool = precision.roster()
    for key in METHODS:
        pool["old-" + key] = pool.pop(key)
        pool[key] = build(selected[key])
    pool["zoh-default"] = MatrixLQR()
    return pool


def manifest(
    holdout: bool,
    selected: dict,
    trials: tuple[Trial, ...],
    names: list[str],
    files: dict[str, str],
    commit: str,
) -> dict:
    """用分组、已选参数、工况元组、策略名、文件摘要和预审提交生成实验清单。"""
    return {
        "protocol": "servo-v1",
        "split": "holdout" if holdout else "dev",
        "runtime": {
            "python": platform.python_version(),
            "system": platform.system(),
            "scipy": scipy.__version__,
            "numpy": np.__version__,
        },
        "reviewed": commit,
        "files": files,
        "networks": precision.fingerprint(),
        "controllers": names,
        "selected": selected,
        "cases": [t.describe() for t in trials],
        "observer": "CartObserver",
        "steps": 90,
        "hz": 15,
    }


def episodes(trials: tuple[Trial, ...], pool: dict[str, Controller]) -> Iterator[dict]:
    """按配对工况 trials 和完整策略字典 pool 产出含原始轨迹的回合。"""
    for trial in trials:
        for name, controller in pool.items():
            row = trial.run(controller, name)
            row["points"] = points(row)
            yield row


def collect(path: Path, rows: Iterator[dict], verify: bool) -> list[dict]:
    """将回合迭代器写入 path，或按 verify 开关逐拍复算，返回删去轨迹的记录。"""
    result = []
    if verify:
        with path.open(encoding="utf8") as source:
            for line, row in zip(source, rows, strict=True):
                _check(json.loads(line), row)
                del row["trace"]
                result.append(row)
    else:
        with path.open("x", encoding="utf8", newline="\n") as target:
            for row in rows:
                target.write(encode(row) + "\n")
                del row["trace"]
                result.append(row)
    return result


def compatible(info: dict, original: dict) -> bool:
    """核对本次清单 info 与原清单 original，兼容两份已归档的旧入口清单。"""
    if encode(info) == encode(original):
        return True
    # 只有原始清单全文匹配才允许旧文件布局和优化历史。控制参数、
    # 运行环境、工况和权重仍逐项比对，后续还要逐拍复算并核对汇总。
    legacy = {
        "2527a0f070ae5a1c33dabe2a8afaf0901295b149958b92863718f10670e47bd4",
        "83a359915bdec6e7787261c9402774e12462d596e36f7bc69f8c73c183dda557",
    }
    if sha256(encode(original).encode()).hexdigest() not in legacy:
        return False
    for method, design in info["selected"].items():
        if any(original["selected"][method][k] != v for k, v in design.items()):
            return False
    previous = {k: original[k] for k in ("selected", "files", "reviewed")}
    return encode(info | previous) == encode(original)


def run(out: Path, *, holdout: bool = False, verify: bool = False) -> dict:
    """在新目录 out 运行评测或按 verify 复算，holdout 仅用于新建正式组。"""
    if verify and holdout:
        raise ValueError("复算只从清单确定工况")
    original = None
    if verify:
        if json.loads((out / "checksums.json").read_bytes()) != study._hashes(out):
            raise ValueError("记录摘要不符")
        original = json.loads((out / "manifest.json").read_bytes())
        holdout = original["split"] == "holdout"
    files = frozen()
    commit = ""
    if holdout:
        review = json.loads(APPROVAL.read_bytes()) if APPROVAL.is_file() else {}
        commit = authorize(review, files)
    selected = load()["selected"]
    trials = plan(holdout)
    pool = roster(selected)
    info = manifest(holdout, selected, trials, list(pool), files, commit)
    if verify:
        if original is None or not compatible(info, original):
            raise ValueError("控制器、实验环境或工况已变更")
    else:
        out.mkdir(parents=True, exist_ok=False)
        (out / "manifest.json").write_text(encode(info), encoding="utf8")
    data = collect(out / "episodes.jsonl", episodes(trials, pool), verify)
    summary = {
        "protocol": "servo-v1",
        "split": info["split"],
        "count": len(data),
        **summarize(data),
    }
    report = out / "summary.json"
    if verify:
        if report.read_text(encoding="utf8") != encode(summary):
            raise ValueError("汇总与逐拍复算不符")
    else:
        report.write_text(encode(summary), encoding="utf8")
        (out / "checksums.json").write_text(encode(study._hashes(out)), encoding="utf8")
    return summary


def main() -> None:
    """读取命令行参数，输出各方法的成功、失败与综合分。"""
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    cli.add_argument("--holdout", action="store_true")
    args = cli.parse_args()
    result = run(
        args.out or args.verify, holdout=args.holdout, verify=bool(args.verify)
    )
    print(result["split"], result["count"])
    for row in result["by_controller"]:
        if row["group"] == "all":
            print(
                row["controller"],
                row["success"],
                row["failure"],
                round(row["points"]["total"], 4),
            )


if __name__ == "__main__":
    main()
