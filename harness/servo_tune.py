"""只在开发工况整定传统控制，保存完整候选，独立复验时不重选参数。"""

from __future__ import annotations

import argparse
import json
from collections.abc import Iterator
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from hashlib import sha256
from math import isclose
from pathlib import Path

from controllers.traditional.pid import PIDGains
from robot_control_lab.cases import GROUPS
from robot_control_lab.core import Controller
from robot_control_lab.models import make_controller
from robot_control_lab.regulators import regulator
from robot_control_lab.study import encode

from .servo_cases import plan
from .servo_design import design
from .servo_score import aggregate, points

ROOT = Path(__file__).resolve().parents[1]
DEV = ROOT / "configs/servo-v1.json"
METHODS = ("pid", "lqr")


def sources() -> dict[str, str]:
    """返回开发与计分源码的 LF 摘要字典，改动后须重新审核。"""
    paths = [
        "harness/servo_cases.py",
        "harness/servo_design.py",
        "harness/servo_score.py",
        "harness/servo_tune.py",
        "robot_control_lab/regulators.py",
        "robot_control_lab/linear.py",
        "robot_control_lab/observer.py",
        "robot_control_lab/precision.py",
        "robot_control_lab/precision_study.py",
        "robot_control_lab/models/__init__.py",
        "robot_control_lab/models/_common.py",
        "robot_control_lab/models/cartpole.py",
        "robot_control_lab/simulation.py",
        "robot_control_lab/study.py",
        "robot_control_lab/cases.py",
        "robot_control_lab/metrics.py",
        "controllers/traditional/pid.py",
        "controllers/traditional/lqr.py",
        "harness/benchmarks/cartpole.py",
    ]
    return {
        p: sha256((ROOT / p).read_text(encoding="utf8").encode()).hexdigest()
        for p in paths
    }


def baseline(method: str) -> dict:
    """返回方法名对应的原控制器参数，原 LQR 保留教学欧拉离散化。"""
    params = asdict(PIDGains()) if method == "pid" else {"q_angle": 1.0, "r_force": 0.1}
    return {"method": method, "index": -1, "params": params}


def build(item: dict) -> Controller:
    """用登记的候选字典 item 创建控制器，负编号为原版本。"""
    method, params = item["method"], item["params"]
    if item["index"] < 0:
        if item != baseline(method):
            raise ValueError("原控制器参数已变动")
        return make_controller("cartpole", method)
    return regulator(method, params)


def evaluate(item: dict) -> dict:
    """给定一份候选字典，返回所有开发工况的分组结果与逐回合成绩。"""
    method = item["method"]
    policy = build(item)
    rows = []
    for trial in plan():
        row = trial.run(policy, method)
        row["points"] = points(row)
        del row["trace"], row["metrics"]["inference_us"]
        rows.append(row)
    return {
        "design": item,
        "all": aggregate(rows, method),
        "groups": {g: aggregate(rows, method, g) for g in GROUPS},
        "episodes": [
            [r["seed"], r["status"], r["reason"], r["points"]["total"]] for r in rows
        ],
    }


def rank(row: dict) -> tuple[int, float, int]:
    """按候选字典 row 返回越界和错误少、总分高、成功多的排序键。"""
    stat = row["all"]
    return -stat["failure"], stat["points"]["total"], stat["success"]


def best(records: list[dict]) -> dict[str, dict]:
    """检查候选记录列表的顺序和数量，返回每种方法的最佳设计字典。"""
    required = [(m, i) for m in METHODS for i in range(-1, 9)]
    if [(r["design"]["method"], r["design"]["index"]) for r in records] != required:
        raise ValueError("必须保留各自的原版与全部九个候选")
    return {
        m: max((r for r in records if r["design"]["method"] == m), key=rank)["design"]
        for m in METHODS
    }


def select(records: list[dict]) -> dict[str, dict]:
    """核对开发记录列表每个候选的配对工况，返回入选设计字典。"""
    selected = best(records)
    ids = [trial.case.seed for trial in plan()]
    for record in records:
        if [row[0] for row in record["episodes"]] != ids:
            raise ValueError("开发记录缺少配对工况")
    return selected


def candidates() -> Iterator[dict]:
    """依次生成两种原版和每种方法三轮各三个设计。"""
    for method in METHODS:
        yield baseline(method)
        for turn in range(3):
            for slot in range(3):
                yield design(method, 3 * turn + slot)


def registry(records: list[dict]) -> dict:
    """从开发记录列表生成含工况、冻结输入和入选配置的登记表。"""
    return {
        "protocol": "servo-v1",
        "sources": sources(),
        "cases": [c.describe() for c in plan()],
        "records": records,
        "selected": select(records),
    }


def compact(data: dict) -> dict:
    """将完整开发登记 data 提取为可复算的候选参数和选优依据，不含轨迹。"""
    records = []
    for row in data["records"]:
        item = row["design"]
        failed, total, wins = rank(row)
        design_fields = (
            "method",
            "index",
            "params",
            "force_row",
            "radius",
            "converged",
        )
        records.append(
            {
                "design": {k: item[k] for k in design_fields if k in item},
                "all": {
                    "failure": -failed,
                    "points": {"total": total},
                    "success": wins,
                },
            }
        )
    return {
        "protocol": data["protocol"],
        "sources": data["sources"],
        "records": records,
        "winners": {m: d["index"] for m, d in data["selected"].items()},
    }


def load(path: Path | None = None) -> dict:
    """默认校验精简配置，指定本地开发文件 path 时校验整份记录，返回含选优的字典。"""
    data = json.loads((path or DEV).read_bytes())
    if path is None:
        selected = best(data["records"])
        if (
            data["protocol"] != "servo-v1"
            or data["sources"] != sources()
            or data["winners"] != {m: d["index"] for m, d in selected.items()}
        ):
            raise ValueError("冻结输入与源码或选优规则不符")
        return data | {"selected": selected}

    # 迁移前的唯一正式开发归档含旧入口文件摘要，仍须逐回合复算。
    legacy = "884c2ffa047367806d57f38d3779f849a941e6ca879049a468308a5bc788721c"
    if sha256(encode(data).encode()).hexdigest() == legacy:
        key = "harness/servo_tune.py"
        data["sources"][key] = sources()[key]
    if encode(data) != encode(registry(data["records"])):
        raise ValueError("开发登记与源码、工况或选优规则不符")
    return data


def check_replay(expected: dict, actual: dict) -> None:
    """对照精简配置 expected 与重跑登记 actual，允许平均分有微小浮点误差。"""
    for old, new in zip(expected["records"], actual["records"], strict=True):
        a, b = rank(old), rank(new)
        if (
            old["design"] != new["design"]
            or a[::2] != b[::2]
            or not isclose(a[1], b[1], abs_tol=1e-7, rel_tol=0)
        ):
            raise ValueError("开发候选成绩与冻结配置不符")
    if actual["selected"] != expected["selected"]:
        raise ValueError("复算选优与冻结配置不符")


def main() -> None:
    """按命令行新建开发记录或只读重跑全部候选，禁止传入正式组。"""
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    mode.add_argument("--replay", action="store_true", help="复算冻结的开发候选")
    args = cli.parse_args()
    if args.out and args.out.exists():
        cli.error("请使用新文件名")
    expected = None if args.out else load(args.verify)
    designs = (
        (item["design"] for item in expected["records"]) if expected else candidates()
    )
    with ProcessPoolExecutor(max_workers=4) as pool:
        records = list(pool.map(evaluate, designs))
    data = registry(records)
    if args.replay and expected:
        check_replay(expected, data)
    elif expected:
        if encode(expected) != encode(data):
            raise ValueError("开发回合或选优与复算不符")
    else:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x", encoding="utf8", newline="\n") as output:
            output.write(encode(data) + "\n")
    for record in records:
        item = record["design"]
        print(item["method"], item["index"], rank(record), flush=True)
    for key, entry in data["selected"].items():
        print(key, entry["index"], entry["params"])


if __name__ == "__main__":
    main()
