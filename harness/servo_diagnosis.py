"""只读分析 servo-v1 留出组 LQR 8 带噪轨迹。单步替换不改变原回合结局。"""

from __future__ import annotations

import argparse
import json
from collections import Counter
from math import ceil, isclose, sqrt
from pathlib import Path
from statistics import fmean
from typing import cast

from robot_control_lab.core import Vector
from robot_control_lab.models._common import rk4
from robot_control_lab.models.cartpole import CartPole
from robot_control_lab.observer import _SIGMA, CartObserver
from robot_control_lab.simulation import Actuator, vector
from robot_control_lab.study import _hashes, encode

from .benchmarks.cartpole import FIELDS, STABLE_LIMITS, State, _motion
from .servo_cases import plan
from .servo_tune import load

_PLANT = CartPole()  # servo-v1 带噪组只改变测量，物理参数、目标和延迟均为标称。
_WINDOW = ceil(0.5 / _PLANT.dt)
_SPEED = STABLE_LIMITS[1]


def _read(root: Path, winner: dict) -> list[dict]:
    """核对 root 归档与冻结的 winner 参数字典，返回配对完整的带噪回合列表。"""
    if json.loads((root / "checksums.json").read_bytes()) != _hashes(root):
        raise ValueError("原始记录摘要不符")
    info = json.loads((root / "manifest.json").read_bytes())
    trials = plan(holdout=True)  # 仅核对工况定义，绝不执行 Trial.run。
    pending = {t.case.seed: t for t in trials}
    if (
        info["protocol"] != "servo-v1"
        or info["split"] != "holdout"
        or info["observer"] != "CartObserver"
        or info["steps"] != _PLANT.steps
        or info["hz"] != 1 / _PLANT.dt
        or info["cases"] != json.loads(encode([t.describe() for t in trials]))
        or winner["index"] != 8
        or any(info["selected"]["lqr"].get(k) != v for k, v in winner.items())
    ):
        raise ValueError("工况、观测器或冻结的 LQR 8 参数不符")

    noise = []
    with (root / "episodes.jsonl").open(encoding="utf8") as source:
        for line in source:
            row = json.loads(line)
            if row["controller_id"] != "lqr":
                continue
            trial = pending.pop(row["seed"], None)
            if (
                trial is None
                or row["scenario"] != trial.case.group
                or tuple(row["initial_state"]) != trial.plant.initial
            ):
                raise ValueError("LQR 工况重复、错位或初态不符")
            if row["scenario"] == "noise":
                noise.append(row)
    if pending:
        raise ValueError("缺少 LQR 8 回合")
    return sorted(noise, key=lambda row: row["seed"])


def _reset_triggered(previous: dict, measured: Vector) -> bool:
    """从上一拍记录 previous 和本拍测量 measured 复核四倍标称标准差门限。"""
    force = previous["applied"][0]
    prior = rk4(
        tuple(previous["observation"]),
        _PLANT.dt,
        lambda x: _motion(cast(State, x), force),
    )
    return any(
        abs(z - p) > 4 * s for z, p, s in zip(measured, prior, _SIGMA, strict=True)
    )


def _resets(trace: list[dict]) -> list[int]:
    """仅用 trace 的测量和已施力校验估计，返回首拍以后整组回退的拍号。"""
    observer = CartObserver()
    resets = []
    force = None
    for i, step in enumerate(trace):
        measured = vector(step["measurement"], 4)
        estimated = observer.update(measured, force)
        if i != step["step"] or any(
            not isclose(a, b, abs_tol=1e-10, rel_tol=0)
            for a, b in zip(estimated, step["observation"], strict=True)
        ):
            raise ValueError("拍号或观测记录不符")
        # 首拍初始化、预测与测量恰好相等均不算异常重置。
        if i and _reset_triggered(trace[i - 1], measured):
            resets.append(i)
        force = vector(step["applied"], 1)
    return resets


def _first_hit(before: Vector, step: dict, gains: Vector) -> dict:
    """对施力前真值 before、当拍记录 step 和推力行 gains 计算单步对照字典。

    状态均按 m、m/s、rad、rad/s 排列。分项是请求力差（N），实际动作另行限幅。
    """
    obs = vector(step["observation"], 4)
    delta = tuple(k * (z - x) for k, z, x in zip(gains, obs, before, strict=True))
    true_request = sum(k * x for k, x in zip(gains, before, strict=True))
    actuator = Actuator(_PLANT.actions)
    request = true_request + sum(delta)
    (applied,) = vector(step["applied"], 1)
    if not (
        isclose(request, step["requested"][0], abs_tol=1e-9)
        and isclose(actuator.apply((request,))[0], applied, abs_tol=1e-9)
    ):
        raise ValueError("记录的 LQR 请求或限幅推力不符")

    # 检查同一物理起点与时序能复原归档中的超速点，避免错拍比较。
    actual = _PLANT.advance(before, (applied,), 0.0)
    if any(
        not isclose(x, y, abs_tol=1e-9, rel_tol=0)
        for x, y in zip(actual, step["state_after"], strict=True)
    ):
        raise ValueError("超速点与原始施力、前态不符")

    # 只替换这一步控制输入，每次都从同一个真实起点出发，不将结果回灌。
    shadow = {}
    for name, replacement in (
        ("v", request - delta[1]),
        ("theta_omega", request - delta[2] - delta[3]),
        ("all", true_request),
    ):
        action = actuator.apply((replacement,))
        shadow[name] = _PLANT.advance(before, action, 0.0)[1]
    return {
        "step": step["step"],
        "before_m_s": before[1],
        "after_m_s": step["state_after"][1],
        "applied_n": applied,
        "true_feedback_n": actuator.apply((true_request,))[0],
        "request_error_n": dict(zip(FIELDS, delta, strict=True)),
        "shadow_after_m_s": shadow,
    }


def _diagnose(row: dict, gains: Vector) -> dict:
    """按回合 row 和冻结反馈 gains 返回末窗超限轴、拍数、重置和首个超速点。"""
    trace = row["trace"]
    if len(trace) != _PLANT.steps:
        raise ValueError("带噪回合未完整记录")
    resets = _resets(trace)
    counts: Counter[str] = Counter()
    first = None
    for step in trace[-_WINDOW:]:
        if step["target"] != [0, 0] or step["next_target"] != [0, 0] or step["pulse"]:
            raise ValueError("仅适用零目标、无外力的带噪组")
        after = vector(step["state_after"], 4)
        for field, x, limit in zip(FIELDS, after, STABLE_LIMITS, strict=True):
            if abs(x) > limit:
                counts[field] += 1
        if first is None and abs(after[1]) > _SPEED:
            # 观测在施力前，state_after 在施力后。上一拍末态才是本拍起点。
            prev = trace[step["step"] - 1]
            first = _first_hit(vector(prev["state_after"], 4), step, gains)
    if row["status"] != ("timeout" if counts else "success"):
        raise ValueError("末窗真值与归档结局不符")
    return {
        "seed": row["seed"],
        "over_steps": dict(counts),
        "first_speed": first,
        "reset_steps": resets,
    }


def diagnose(root: Path) -> dict:
    """读取显式目录 root，返回各回合与首次超速的统计字典，不改原文件。"""
    winner = load()["selected"]["lqr"]
    gains = vector(winner["force_row"], 4)
    rows = [_diagnose(row, gains) for row in _read(root, winner)]
    hits = [r["first_speed"] for r in rows if r["first_speed"] is not None]
    resets = [i for r in rows for i in r["reset_steps"]]
    return {
        "protocol": "servo-v1",
        "scope": "holdout/lqr8/noise",
        "n": len(rows),
        "window_steps": _WINDOW,
        "timeout": sum(bool(r["over_steps"]) for r in rows),
        "overlap": Counter(
            "+".join(f for f in FIELDS if f in r["over_steps"]) or "none" for r in rows
        ),
        "speed_cases": len(hits),
        "already_over_before": sum(abs(h["before_m_s"]) > _SPEED for h in hits),
        "total_resets": len(resets),
        "tail_resets": sum(i >= _PLANT.steps - _WINDOW for i in resets),
        "shadow_in_speed_band": {
            channel: sum(abs(h["shadow_after_m_s"][channel]) <= _SPEED for h in hits)
            for channel in ("v", "theta_omega", "all")
        },
        "first_request_error_rms_n": {
            f: sqrt(fmean(h["request_error_n"][f] ** 2 for h in hits)) if hits else None
            for f in FIELDS
        },
        "episodes": rows,
    }


def main() -> None:
    """从命令行读取既有归档路径，向标准输出写出诊断 JSON，无返回值。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="含 checksums.json 的正式结果目录")
    args = parser.parse_args()
    print(encode(diagnose(args.archive)))


if __name__ == "__main__":
    main()
