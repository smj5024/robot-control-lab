"""用网页同源噪声比较原始反馈和卡尔曼反馈。固定控制器，开发和复验分开运行。"""

from __future__ import annotations

import argparse
import gzip
import json
from copy import copy
from dataclasses import asdict, replace
from hashlib import sha256
from math import degrees, radians, sqrt
from pathlib import Path
from random import Random
from statistics import fmean

import numpy as np

from robot_control_lab.cart_filter import DEFAULT_FORCE_STD, CartKalman
from robot_control_lab.core import Controller, Vector
from robot_control_lab.dense_filter import DenseKalman
from robot_control_lab.mpc import LinearMPC, Tuning

from .clean_study import FREEZE, digest, encode, inputs, locked
from .clean_trials import controller
from .dense_feedback import DenseCase
from .feedback_cases import SENSOR_SIGMA, NoiseCase
from .servo_tune import ROOT

GROUPS = ("sensor", "both", "pulse", "mismatch")
CANDIDATES = (0.005, 0.02, 0.08)
SPLITS = {"dev": (82561000, 12), "validation": (82661000, 64), "dense": (82761000, 64)}
LOCK = ROOT / "configs/feedback-selected.json"


def policies() -> dict[str, dict | Tuning]:
    """无入参。核对冻结输入并返回三种方法的参数字典，禁止按反馈方式换增益。"""
    _, chosen, files = inputs()
    params = locked(FREEZE, files)["params"]
    return {
        "pid": chosen["pid"],
        "lqr": chosen["lqr"],
        "mpc": Tuning(**(params | {"q": tuple(params["q"])})),
    }


def cases(split: str) -> list[tuple[str, NoiseCase]]:
    """按 split（开发、复验或高频对照）返回组名和工况对，四组共用同一批起点。"""
    first, size = SPLITS[split]
    result = []
    for i in range(size):
        rng = Random(first + i)
        sign = (-1) ** i
        case = NoiseCase(first + i, sign * rng.uniform(4, 18))
        pulse = rng.choice((-1, 1)) * rng.uniform(1.4, 3.8)
        mass = 1 + rng.choice((-1, 1)) * rng.uniform(0.05, 0.15)
        length = 1 + rng.choice((-1, 1)) * rng.uniform(0.05, 0.15)
        result.extend(
            [
                ("sensor", replace(case, motor=0.0)),
                ("both", case),
                ("pulse", replace(case, pulse=pulse)),
                ("mismatch", replace(case, mass=mass, length=length)),
            ]
        )
    return result


def _metrics(trace: list[list[float]]) -> dict:
    """输入完整轨迹 trace（90 行 18 列），返回同轨估计误差和末段真值指标。"""
    data = np.asarray(trace)
    # 决策输入在本拍动作之前，末段评分在每拍结束后，不能错开一拍比较。
    measured = data[:, 4:8] - data[:, :4]
    estimated = data[:, 8:12] - data[:, :4]
    error = np.sqrt(np.mean(estimated**2, axis=0))
    tail = data[-30:, 14:18]
    limits = np.array([0.02, 0.05, radians(1), radians(5)])
    return {
        "normalized": float(np.mean((estimated / SENSOR_SIGMA) ** 2)),
        "measured_rmse": np.sqrt(np.mean(measured**2, axis=0)).tolist(),
        "estimate_rmse": error.tolist(),
        "angle_deg": degrees(error[2]),
        "omega_deg_s": degrees(error[3]),
        "velocity_cm_s": 100 * sqrt(fmean(tail[:, 1] ** 2)),
        "position_cm": 100 * sqrt(fmean(tail[:, 0] ** 2)),
        "delta_n": sqrt(fmean(np.diff(data[-31:, 13]) ** 2)),
        "exceeded": np.any(np.abs(tail[-8:]) > limits, axis=0).tolist(),
    }


def _request(policy: Controller, obs: Vector, ref: Vector) -> Vector:
    """按策略 policy、可见状态 obs 和目标 ref 求力元组，仅数值退化时换尺度重算。"""
    try:
        return policy.act(obs, ref)
    except ArithmeticError:
        if not isinstance(policy, LinearMPC) or ref != (0.0, 0.0):
            raise

    # 零目标线性预测的状态、上拍力和所有边界同时除以十，整个二次目标除以百。
    # 这能避免大目标值让 SLSQP 线搜索失败，恢复单位后仍按原公差验整段规划。
    scaled = copy(policy)
    scaled.previous /= 10
    scaled.bounds = policy.bounds / 10
    plan = np.asarray(scaled.solve(tuple(v / 10 for v in obs)), dtype=np.float64)
    plan *= 10.0
    z = np.asarray((*obs, policy.previous))
    error = policy.g @ (plan - policy.prediction.free @ z) + policy.gain @ z
    gap = (error - policy.bounds)[: policy.hard]
    if not np.isfinite(plan).all() or gap.max(initial=0) > 1e-7:
        raise ArithmeticError("换算后预测输入违反幅值或力差约束")
    np.copyto(policy.plan, plan)
    policy.previous = float(plan[0])
    return (policy.previous,)


def simulate(
    case: NoiseCase, spec: Tuning | dict, estimator: CartKalman | None
) -> tuple[dict, list[list[float]]]:
    """按工况 case、控制参数 spec 和可选 estimator 运行，返回回合指标和 SI 轨迹。"""
    if isinstance(estimator, DenseKalman) and case.scale:
        case = DenseCase(**asdict(case))
    sim = case.make_sim(estimator)
    policy = controller(case.clean(), spec)
    policy.reset()
    obs, ref = sim.reset()
    trace = []
    recovery = None
    boosts = 0
    status, error = "timeout", ""
    while not sim.done:
        before = [*sim.state, *sim.measurement, *obs]
        boosts += int(estimator is not None and estimator.boost)
        try:
            command = _request(policy, obs, ref)
            step = sim.step(command)
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            status, error = "error", str(exc)
            break
        if isinstance(policy, LinearMPC):
            policy.applied(step.applied[0])
        trace.append([*before, command[0], step.applied[0], *step.state])
        obs, ref = step.observation, step.target
        # 第 34 拍结束后外力撤去，只统计其后连续稳定的 8 拍。
        if case.pulse and recovery is None and sim.index >= 42 and sim.dwell >= 8:
            recovery = (sim.index - 34) * sim.plant.dt
        if step.terminated:
            status = "failed"
        elif step.success:
            status = "success"
    row = dict(status=status, error=error, recovery_s=recovery, boosts=boosts)
    if status in ("success", "timeout"):
        row.update(_metrics(trace))
    return row, trace


def simulate_fast(
    case: NoiseCase, spec: Tuning | dict
) -> tuple[dict, list[list[float]]]:
    """输入工况 case、冻结控制参数 spec，返回高频反馈的指标和每拍 18 列轨迹。"""
    observer = DenseKalman(scale=case.scale) if case.scale else None
    return simulate(case, spec, observer)


def rank(rows: list[dict]) -> tuple:
    """只接收开发回合 rows，按异常和越界、恢复、达标和归一化误差返回排序元组。"""
    if not rows or any(row["split"] != "dev" for row in rows):
        raise ValueError("禁止用复验数据选择估计器")
    return (
        sum(r["status"] in ("failed", "error") for r in rows),
        -sum(r["recovery_s"] is not None for r in rows),
        -sum(r["status"] == "success" for r in rows),
        fmean(r.get("normalized", 1e9) for r in rows),
    )


def summarize(rows: list[dict]) -> dict:
    """输入配对回合 rows，返回分组统计。计数不删失败，连续量用共同完整回合。"""
    result: dict = {}
    for group in GROUPS:
        result[group] = {}
        for method in ("pid", "lqr", "mpc"):
            batch = [r for r in rows if r["group"] == group and r["method"] == method]
            if not batch:
                raise ValueError("缺少完整的控制器或工况组")
            dropped = {r["seed"] for r in batch if "normalized" not in r}
            raw = {r["seed"]: r for r in batch if r["mode"] == "raw"}
            if not raw or len(raw) != sum(r["mode"] == "raw" for r in batch):
                raise ValueError("缺少直接测量基线或存在重复样本")
            stats: dict = {}
            result[group][method] = stats
            for mode in sorted({r["mode"] for r in batch}):
                all_rows = [r for r in batch if r["mode"] == mode]
                keep = [r for r in all_rows if r["seed"] not in dropped]
                if {r["seed"] for r in all_rows} != set(raw) or len(all_rows) != len(
                    raw
                ):
                    raise ValueError("工况未成对或存在重复样本")
                values: dict = stats.setdefault(
                    mode,
                    {
                        "n": len(all_rows),
                        "paired": len(keep),
                        "recovered": sum(r["recovery_s"] is not None for r in all_rows),
                    },
                )
                for status in ("success", "timeout", "failed", "error"):
                    values[status] = sum(r["status"] == status for r in all_rows)
                pairs = [
                    (raw[r["seed"]]["status"] == "success", r["status"] == "success")
                    for r in all_rows
                ]
                values["gain"] = pairs.count((False, True))
                values["loss"] = pairs.count((True, False))
                if not keep:
                    continue
                for key in (
                    "angle_deg",
                    "omega_deg_s",
                    "velocity_cm_s",
                    "position_cm",
                    "delta_n",
                    "measured_rmse",
                    "estimate_rmse",
                    "boosts",
                ):
                    values[key] = np.mean([r[key] for r in keep], axis=0).tolist()
                values["exceeded"] = np.sum(
                    [r["exceeded"] for r in keep], axis=0
                ).tolist()
    return result


def _inputs() -> dict:
    """无入参。返回实验新增源码与三控制器选择清单的文本摘要。"""
    return {
        p.relative_to(ROOT).as_posix(): digest(p)
        for p in (
            FREEZE,
            ROOT / "robot_control_lab/cart_filter.py",
            ROOT / "harness/feedback_cases.py",
            ROOT / "harness/dense_feedback.py",
            ROOT / "robot_control_lab/dense_filter.py",
            Path(__file__).resolve(),
        )
    }


def run(out: Path, validation: bool = False, *, dense: bool = False) -> dict:
    """在新目录 out 保存开发、复验 validation 或高频对照 dense，返回汇总字典。"""
    if validation and dense:
        raise ValueError("请分别运行两个独立批次")
    split = "dense" if dense else "validation" if validation else "dev"
    methods = policies()
    sources = _inputs()
    if split != "dev":
        selected = json.loads(LOCK.read_bytes())
        if (
            selected["files"] != sources
            or selected["force_std"] != DEFAULT_FORCE_STD
            or DEFAULT_FORCE_STD not in CANDIDATES
        ):
            raise ValueError("冻结输入或入选参数不符")
    schedule = cases(split)
    out.mkdir(parents=True, exist_ok=False)
    manifest = dict(
        split=split,
        files=sources,
        candidates=CANDIDATES,
        cases=[(g, asdict(c)) for g, c in schedule],
        trace=[
            "state[4]",
            "measurement[4]",
            "estimate[4]",
            "request",
            "force",
            "next_state[4]",
        ],
    )
    (out / "manifest.json").write_text(encode(manifest), encoding="utf8")
    rows = []
    with gzip.open(out / "traces.jsonl.gz", "xt", encoding="utf8") as log:
        for group, case in schedule:
            options: dict[str, CartKalman | None] = {"raw": None}
            if split != "dev":
                options["kf"] = CartKalman()
                if dense:
                    options["fast"] = DenseKalman()
                elif group == "pulse":
                    options["fixed"] = CartKalman(gate=None)
            else:
                options.update({str(v): CartKalman(force_std=v) for v in CANDIDATES})
            for method, spec in methods.items():
                for mode, observer in options.items():
                    row, trace = simulate(case, spec, observer)
                    row.update(
                        split=split,
                        method=method,
                        mode=mode,
                        group=group,
                        seed=case.seed,
                    )
                    rows.append(row)
                    log.write(encode(dict(row=row, trace=trace)) + "\n")
    summary = summarize(rows)
    if split == "dev":
        ranks = {
            str(v): rank([r for r in rows if r["mode"] == str(v)]) for v in CANDIDATES
        }
        winner = min(CANDIDATES, key=lambda v: ranks[str(v)])
        choice = dict(force_std=winner, files=sources)
        (out / "ranks.json").write_text(encode(ranks), encoding="utf8")
        (out / "selection.json").write_text(encode(choice), encoding="utf8")
        print(encode(ranks), winner)
    (out / "summary.json").write_text(encode(summary), encoding="utf8")
    checks = {p.name: sha256(p.read_bytes()).hexdigest() for p in out.iterdir()}
    (out / "checksums.json").write_text(encode(checks), encoding="utf8")
    print(split, len(rows))
    return summary


def main() -> None:
    """无入参。按命令行指定的批次和输出目录执行配对研究，无返回值。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    batch = parser.add_mutually_exclusive_group()
    batch.add_argument("--validation", action="store_true")
    batch.add_argument("--dense", action="store_true")
    args = parser.parse_args()
    run(args.out, args.validation, dense=args.dense)


if __name__ == "__main__":
    main()
