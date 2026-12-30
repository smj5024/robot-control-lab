"""无噪声直立任务。开发组选参后锁定输入，再在从未参与选择的工况上比较。"""

from __future__ import annotations

import argparse
import gzip
import json
import platform
from dataclasses import asdict, replace
from hashlib import sha256
from pathlib import Path

import numpy as np
import scipy

from robot_control_lab.mpc import Tuning
from robot_control_lab.regulators import MatrixLQR

from .clean_cases import CleanCase, plan
from .clean_score import counts, paired, ranking
from .clean_trials import episode, equivalence
from .servo_tune import ROOT, build, load, sources

SPEC = ROOT / "configs/clean-v1.json"
FREEZE = ROOT / "configs/clean-selected.json"


def encode(value: object) -> str:
    """将 value 编码成稳定 JSON 字符串，拒绝把 NaN 写入实验记录。"""
    return json.dumps(value, ensure_ascii=False, allow_nan=False, sort_keys=True)


def digest(path: Path) -> str:
    """计算 path 文本文件的 LF 摘要，返回十六进制字符串。"""
    return sha256(path.read_text(encoding="utf8").encode()).hexdigest()


def inputs() -> tuple[dict, dict, dict]:
    """无入参。返回协议、原始最优参数和影响复算的输入文件摘要。"""
    cfg = json.loads(SPEC.read_bytes())
    paths = [
        SPEC,
        ROOT / "configs/servo-v1.json",
        *(ROOT / "robot_control_lab/mpc").glob("*.py"),
        *(ROOT / "harness").glob("clean_*.py"),
        ROOT / "robot_control_lab/core.py",
    ]
    files = sources() | {p.relative_to(ROOT).as_posix(): digest(p) for p in paths}
    if files["configs/servo-v1.json"] != cfg["baselines_sha256"]:
        raise ValueError("PID 和 LQR 选参清单发生变化")
    chosen = load()["selected"]
    if (chosen["pid"]["index"], chosen["lqr"]["index"]) != (2, 8):
        raise ValueError("基线不符")
    return cfg, chosen, files


def run_method(
    out: Path, cases: tuple[CleanCase, ...], name: str, spec: Tuning | dict
) -> list[dict]:
    """用 spec 在完整 cases 上运行 name，轨迹写入 out，返回回合指标列表。"""
    rows = []
    timings = []
    with gzip.open(out / (name + ".jsonl.gz"), "xt", encoding="utf8") as stream:
        for case in cases:
            row, trace, cost = episode(case, spec)
            stream.write(encode({"row": row, "trace": trace}) + "\n")
            rows.append(row)
            timings.extend(cost)
    # 时钟结果另存，不进选参或可复算摘要。
    with (out / "timing.jsonl").open("a", encoding="utf8") as dest:
        cost_us = np.asarray(timings) / 1000
        dest.write(
            encode(
                dict(
                    name=name,
                    steps=len(cost_us),
                    us=np.percentile(cost_us, [50, 95, 99]).tolist()
                    if timings
                    else None,
                )
            )
            + "\n"
        )
    return rows


def search(out: Path, cases: tuple[CleanCase, ...], cfg: dict, lqr: MatrixLQR) -> dict:
    """按 cfg 在开发 cases 上分三轮搜索，保存所有记录至 out 并返回入选参数。"""
    if not cases or any(not c.key.startswith("dev-") for c in cases):
        raise ValueError("只能在开发组调参")
    # 统一让 R=1，Q/R 决定反馈。首轮 P 也同比例缩放。
    start = tuple(q / lqr.r_force for q in lqr.q_diag)
    best = Tuning(12, start)
    records: list[dict] = []
    for turn in range(3):
        if turn == 0:
            group = [replace(best, horizon=n) for n in cfg["horizons"]]
        elif turn == 1:
            group = [replace(best, q=tuple(q)) for q in cfg["states"]]
        else:
            group = [replace(best, slew_cost=v) for v in cfg["slew_costs"]]
        if len(group) != 3:
            raise ValueError("每轮只登记三个候选")
        for j, option in enumerate(group, 1):
            name = f"trial-{turn + 1}-{j}"
            rows = run_method(out, cases, name, option)
            score = ranking(rows, cfg["normalizers"])
            record = dict(name=name, params=asdict(option), rank=score, **counts(rows))
            records.append(record)
            with (out / "search.jsonl").open("a", encoding="utf8") as f:
                f.write(encode(record) + "\n")
            print(name, score, record["fallbacks"], flush=True)
        # 含前轮优胜者，平分时保留较早设计，避免强迫引入无效惩罚。
        winner = min(records, key=lambda r: r["rank"])
        if winner["error"] or not winner["success"]:
            raise ArithmeticError("没有可用候选，保留原始记录")
        best = Tuning(**winner["params"])
    return winner


def locked(path: Path, files: dict) -> dict:
    """从 path 读取开发决策，核验文件清单 files 和冻结参数，返回已选项。"""
    data = json.loads(path.read_bytes())
    if files != data["files"] or data["id"] != "cart-clean-v1":
        raise ValueError("冻结后代码或参数发生变化，不能在旧工况上选新方案")
    # 预先锁定开发组的入选编号及所有权重，拒绝只改配置就更换复验对象。
    stamp = "c398c70287bdb7b4ec88e62eafa47242d7b4b98f1c975d4a0b052f5037ce9e31"
    if sha256(encode(data["winner"]).encode()).hexdigest() != stamp:
        raise ValueError("入选方案与开发冻结结果不一致")
    return data["winner"]


def run(out: Path, validation: bool = False) -> dict:
    """在空路径 out 运行开发或冻结复验，validation 为复验开关，返回摘要字典。"""
    cfg, chosen, files = inputs()
    lqr = build(chosen["lqr"])
    if not isinstance(lqr, MatrixLQR):
        raise TypeError("缺少离散 LQR")
    errors = equivalence(lqr, cfg["horizons"])
    split = "validation" if validation else "dev"
    selected = locked(FREEZE, files) if validation else None
    cases = plan(split)
    out.mkdir(parents=True, exist_ok=False)
    info = dict(
        id=cfg["id"],
        split=split,
        files=files,
        equivalence=errors,
        baselines={m: v["params"] for m, v in chosen.items()},
        runtime=[platform.python_version(), np.__version__, scipy.__version__],
        cases=[asdict(c) for c in cases],
        config=cfg,
        trace=[
            "x_m",
            "v_m_s",
            "theta_rad",
            "omega_rad_s",
            "requested_N",
            "applied_N",
            "disturbance_scale",
            "dwell",
        ],
    )
    (out / "manifest.json").write_text(encode(info), encoding="utf8")
    records = {m: run_method(out, cases, m, chosen[m]) for m in ("pid", "lqr")}
    if selected is None:
        winner = search(out, cases, cfg, lqr)
        # 单独冻结选择，不把运行目录或完整搜索流水作为复验输入。
        freeze = dict(
            id=cfg["id"],
            files=files,
            winner={"name": winner["name"], "params": winner["params"]},
        )
        (out / "selection.json").write_text(encode(freeze), encoding="utf8")
        with gzip.open(
            out / (winner["name"] + ".jsonl.gz"), "rt", encoding="utf8"
        ) as stream:
            records["mpc"] = [json.loads(line)["row"] for line in stream]
        selected = freeze["winner"]
    else:
        params = selected["params"]
        spec = Tuning(**(params | {"q": tuple(params["q"])}))
        records["mpc"] = run_method(out, cases, "mpc", spec)
    summary = dict(
        split=split, selected=selected, groups=paired(records, cfg["bootstrap"])
    )
    (out / "summary.json").write_text(encode(summary), encoding="utf8")
    checks = {p.name: sha256(p.read_bytes()).hexdigest() for p in out.iterdir()}
    (out / "checksums.json").write_text(encode(checks), encoding="utf8")
    return summary


def main() -> None:
    """无入参。读取命令行输出目录和复验开关，打印配对成功数，无返回值。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--validation", action="store_true")
    args = parser.parse_args()
    result = run(args.out, args.validation)
    print(result["selected"])
    for row in result["groups"]:
        print(row["id"], row["n"], *(row[k]["success"] for k in ("pid", "lqr", "mpc")))


if __name__ == "__main__":
    main()
