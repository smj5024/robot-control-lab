"""只改当前拍角测量，分解同一闭环历史下从卡尔曼校正到实际推力的变化。"""

from __future__ import annotations

import argparse
from copy import copy
from math import sqrt
from pathlib import Path
from statistics import fmean

from robot_control_lab import study
from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from robot_control_lab.core import Vector
from robot_control_lab.simulation import Simulator

from . import estimation_study as old
from .estimation_cases import Sample
from .kalman_study import _digest
from .mpc_trials import baseline
from .phase_cases import SPEC, plan, settings
from .servo_tune import ROOT
from .stability_study import inputs

MASKS = {"theta": (2,), "omega": (3,), "pole": (2, 3)}


def evaluate(ctrl: CartMPC, y: Vector, u: Vector | None) -> dict:
    """输入闭环 ctrl、四维测量 y 与上拍实加力 u（N），推进滤波并返回当拍力与模式。"""
    x = ctrl.observer.update(y, u)
    target = (0.0, 0.0)
    raw = ctrl.base.act(x, target)[0]
    command = ctrl.act(x, target)[0]
    mode = (
        "lqr"
        if not ctrl.active
        else ("high" if ctrl.energy > ctrl.cfg.switch_N**2 else "low")
    )
    return dict(state=x, raw=raw, force=min(10.0, max(-10.0, command)), mode=mode)


def one(sample: Sample, cfg: MPCConfig) -> dict:
    """给定诊断样本 sample 和冻结参数 cfg，返回当拍去噪前后的力差及估计变化。"""
    t = sample.trial
    if t.case.split != "dev" or sample.group not in ("noise15", "pulse"):
        raise ValueError("仅供测量通道诊断")
    policy, a12 = baseline()
    ctrl = CartMPC(policy, AppliedEstimate(a12), cfg)
    sim = Simulator(t.case, plant=t.plant)
    y, _ = sim.reset()
    u = None
    rows = []
    while not sim.done:
        i = sim.index
        period = ""
        if sample.group == "noise15" and i >= 60:
            period = "last30"
        if sample.group == "pulse" and 31 <= i < 35:
            period = "shock"
        if sample.group == "pulse" and 35 <= i < 50:
            period = "return"
        forks = {}
        if period:
            for label, axes in MASKS.items():
                # 在本拍滤波之前复制。矩阵模型和无记忆反馈只读共用，后验独立。
                clone = copy(ctrl)
                clone.observer = copy(ctrl.observer)
                clone.observer.covariance = ctrl.observer.covariance.copy()
                ideal = tuple(sim.state[j] if j in axes else v for j, v in enumerate(y))
                forks[label] = evaluate(clone, ideal, u)
        actual = evaluate(ctrl, y, u)
        if period:
            for label, v in forks.items():
                rows.append(
                    dict(
                        step=i,
                        period=period,
                        mask=label,
                        theta=actual["state"][2] - v["state"][2],
                        omega=actual["state"][3] - v["state"][3],
                        raw=actual["raw"] - v["raw"],
                        force=actual["force"] - v["force"],
                        switch=actual["mode"] != v["mode"],
                    )
                )
        # 只有完整含噪的命令送入真实下一拍，反事实不改变后续输入。
        result = sim.step((actual["force"],))
        u, y = result.applied, result.observation
    return dict(
        case_id=sample.key, rows=rows, steps=sim.index, failed=result.terminated
    )


def run(folder: Path, verify: bool) -> dict:
    """在新目录 folder 执行或以 verify 只读复算开发诊断，返回各阶段均方根差。"""
    if verify:
        old._document(folder / "checksums.json", study._hashes(folder), True)
    else:
        folder.mkdir(parents=True, exist_ok=False)
    files, params = inputs()
    for source in (Path(__file__), SPEC, ROOT / "harness/phase_cases.py"):
        files[source.relative_to(ROOT).as_posix()] = _digest(source)
    samples = plan("probe")
    old._document(
        folder / "manifest.json",
        dict(sources=files, settings=settings(), method="a12+m33"),
        verify,
    )
    rows = []
    cfg = MPCConfig(**params["m33"])
    with (folder / "episodes.jsonl").open(
        "r" if verify else "x", encoding="utf8", newline="\n"
    ) as f:
        for sample in samples:
            data = one(sample, cfg)
            old._record(f, data, verify)
            if data["failed"]:
                raise ValueError("诊断出现物理失败")
            rows.extend(data["rows"])
        if verify and f.read(1):
            raise ValueError("诊断回合多余")
    report = {}
    for period in ("last30", "shock", "return"):
        for mask in MASKS:
            group = [r for r in rows if r["period"] == period and r["mask"] == mask]
            item = {
                k: sqrt(fmean(r[k] ** 2 for r in group))
                for k in ("theta", "omega", "raw", "force")
            }
            report[period + "/" + mask] = dict(
                item, n=len(group), switch=sum(r["switch"] for r in group)
            )
    old._document(folder / "summary.json", report, verify)
    if not verify:
        old._document(folder / "checksums.json", study._hashes(folder), False)
    return report


def main() -> None:
    """无入参。按命令行运行通道诊断，并打印力差均方根（N）。"""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    args = parser.parse_args()
    for k, v in run(args.out or args.verify, args.verify is not None).items():
        print(k, v["n"], round(v["raw"], 6), round(v["force"], 6), v["switch"])


if __name__ == "__main__":
    main()
