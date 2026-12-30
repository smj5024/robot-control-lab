"""新开发组检验 m33 速度目标不可行时的两种处理，不搜索权重或修改控制库。"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import partial
from itertools import product
from math import radians
from pathlib import Path
from random import Random
from statistics import fmean

import numpy as np

from robot_control_lab import study
from robot_control_lab.cart_mpc import AppliedEstimate, MPCConfig
from robot_control_lab.cases import Scenario
from robot_control_lab.core import Vector
from robot_control_lab.precision_study import _position
from robot_control_lab.simulation import Simulator
from robot_control_lab.study import episode

from . import (
    brake_trials,
    mpc_stats,
    mpc_trials,
    recovery_trials,
    stability_cases,
    stability_study,
)
from . import estimation_study as old
from .estimation_cases import Sample, registration
from .estimation_score import terminal
from .innovation_cases import _seeds
from .jitter_probe import jitter
from .jitter_selection import design
from .kalman_study import _digest
from .mpc_trials import baseline
from .servo_cases import Start, Trial
from .servo_score import points
from .servo_tune import ROOT
from .stability_stats import LIMIT, window
from .stability_trials import END, WINDOW, Loop, starts

SPEC = ROOT / "configs/fallback-v1.json"


def plan(cfg: dict) -> tuple[Sample, ...]:
    """核对开发配置 cfg 的新种子，返回受扰及同种子无外力对照元组。"""
    previous = stability_cases.settings()
    spec = cfg["dev"]
    # 新批次位于全部已登记开发与保留随机源之外，锁定范围防止复用。
    if (
        cfg["id"] != "cart-fallback-v1"
        or cfg["policy"] != "m33"
        or cfg["trials"] != ["relax", "edge"]
        or spec
        != {"initial": 30750031, "sensor": 30750100, "bootstrap": 30938031, "pairs": 96}
        or min(_seeds(spec) | {spec["bootstrap"]})
        <= max(
            stability_cases.previous._historical_seeds()
            | _seeds(previous["dev"])
            | {previous["dev"]["bootstrap"]}
        )
        or any(cfg[k] != previous[k] for k in ("noise", "resamples", "pulses_N"))
    ):
        raise ValueError("冲突试验登记不符")
    levels = registration()["groups"]
    rng = Random(spec["initial"])
    forces = [s * n for s, n in product((1, -1), cfg["pulses_N"])]
    scales = list(product((0.88, 1.12), (0.90, 1.10))) * 2
    samples = []
    for block in range(spec["pairs"]):
        i = block % 8
        if i == 0:
            rng.shuffle(forces)
            rng.shuffle(scales)
        frac = (block + rng.uniform(0.1, 0.9)) / spec["pairs"]
        initial = (
            rng.uniform(-0.12, 0.12),
            rng.uniform(-0.14, 0.14),
            radians(3 + 11 * frac),
            rng.uniform(-0.14, 0.14),
        )
        for j, side in enumerate((1, -1)):
            seed = spec["sensor"] + 2 * block + j
            state = tuple(side * x for x in initial)
            for group, noise in levels.items():
                kind = "noise" if noise else "nominal"
                mass = length = 1.0
                pulse = 0.0
                if group == "changed":
                    kind = "parameters"
                    mass, length = scales[i]
                elif group == "pulse":
                    kind = "disturbance"
                    pulse = side * forces[i] / 4
                case = Scenario(
                    "cartpole",
                    seed,
                    kind,
                    scale=mass,
                    noise=noise,
                    pulse=pulse,
                    split="dev",
                )
                trial = Trial(case, Start(0, mass, length, state))
                samples.append(Sample(block, group, trial))
    return tuple(samples)


def correction(
    command: float,
    previous: float,
    raw: float,
    drift: float,
    gain: float,
    cfg: MPCConfig,
    edge: bool,
) -> float:
    """由原命令、上拍力、反馈力（N）、无力速度与增益，按 cfg 和 edge 返回冲突拍力。"""
    # 本模型向右推力对应正速度增益。两项力限制无交集时保持原控制器的裁剪动作。
    if gain <= 0 or not cfg.margin:
        raise ValueError("仅适用带扶杆余量的正向速度模型")
    if abs(drift + gain * command) <= LIMIT:
        return command
    low = max(-10.0, previous - cfg.limit, raw - cfg.margin, (-LIMIT - drift) / gain)
    high = min(10.0, previous + cfg.limit, raw + cfg.margin, (LIMIT - drift) / gain)
    if low > high:
        return command
    # 固定第一拍后，剩余两拍最优代价仍为凸函数。缩窄第一拍区间时，
    # 原最优点投影到新区间就是新最优第一拍。后两拍会在下一次重新规划。
    goal = -drift / gain if edge else command
    return float(min(high, max(low, goal)))


class Fallback(mpc_trials.RecordedMPC):
    """开发专用 m33 变体。edge 选择边界修正，original 保存未修正命令序列。"""

    edge = False

    def reset(self) -> None:
        """无入参。清空本回合原始命令和控制记忆。"""
        super().reset()
        self.original: list[float] = []

    def act(self, observation: Vector, target: Vector) -> Vector:
        """按四维估计 observation 和目标 target 返回力（N），只处理当拍冲突。"""
        before = self.soft_misses
        command = super().act(observation, target)
        self.original.append(command[0])
        if before == self.soft_misses:
            return command
        obs = self.observer
        assert obs.previous is not None
        return (
            correction(
                command[0],
                obs.previous,
                self.base.act(observation, target)[0],
                float(obs.a[1] @ observation),
                float(obs.b[1]),
                self.cfg,
                self.edge,
            ),
        )


def variant(obs: AppliedEstimate, cfg: MPCConfig, name: str) -> Fallback:
    """用估计器 obs、m33 参数 cfg 与试验名 name 返回对应控制器。"""
    control = Fallback(baseline()[0], obs, cfg)
    control.edge = name == "edge"
    return control


def candidate(sample: Sample, name: str, cfg: MPCConfig) -> dict:
    """给定样本 sample、处理名 name 与冻结 m33 参数 cfg 返回原时长闭环记录。"""
    obs = AppliedEstimate(baseline()[1])
    control = variant(obs, cfg, name)
    t = sample.trial
    sim = Simulator(t.case, plant=t.plant, estimator=obs)
    row = episode(sim, control, name, metric=_position)
    row["metrics"].pop("inference_us", None)
    trace = row["trace"]
    changed = []
    for i, (s, active, u) in enumerate(
        zip(trace, control.enabled, control.original, strict=True)
    ):
        del s["inference_ns"]
        s.update(mpc=active, original=u)
        if s["requested"][0] != u:
            changed.append(i)
    row.update(
        case_id=sample.key,
        group=sample.group,
        block=sample.block,
        points=points(row),
        jitter=jitter(row) if trace else None,
        terminal=terminal(row),
        soft_misses=control.soft_misses,
        changes=changed,
    )
    return row


def compare(sample: Sample, *, params: dict) -> list[dict]:
    """在样本 sample 按冻结配置 params 返回四组原时长结果及外力附加诊断。"""
    cfg = MPCConfig(**params["m33"])
    rows = mpc_trials.compare(
        sample, params={k: params[k] for k in ("g13", "m33")}, guard=design()["g13"]
    )
    for name in ("relax", "edge"):
        row = candidate(sample, name, cfg)
        stop = next(iter(row["changes"]), None)
        if row["trace"][:stop] and any(
            a["applied"] != b["applied"] or a["state_after"] != b["state_after"]
            for a, b in zip(row["trace"][:stop], rows[1]["trace"][:stop], strict=True)
        ):
            raise ValueError("首次修正前偏离 m33")
        rows.append(row)
    for row in rows:
        recovery_trials._audit(row, cfg.limit)
        brake_trials._diagnose(row, END)
        if sample.group == "pulse":
            key = row["controller_id"]
            loop = Loop(sample, key if key in ("m33", "g13") else "m33", params)
            if key in ("relax", "edge"):
                loop.control = variant(loop.obs, cfg, key)
            trace = []
            while not loop.sim.done:
                trace.append(loop.step())
            if any(
                a["after"] != b["state_after"] or a["applied"] != b["applied"][0]
                for a, b in zip(trace[:END], row["trace"], strict=True)
            ):
                raise ValueError("加时改变原轨迹")
            first = next(iter(starts(trace)), None)
            if first != row["first_hold"]:
                raise ValueError("恢复时刻不符")
            row["extra"] = trace[END:]
            row["hold45"] = (
                window(trace[first : first + WINDOW])["hold45"] if first else 0
            )
    return rows


def summarize(data: dict, samples: tuple[Sample, ...], spec: dict) -> dict:
    """用逐回合摘要 data、登记样本 samples 和开发种子 spec 返回配对结果。"""
    result = mpc_stats.summarize(data, samples, spec)
    n = spec["pairs"]
    draws = np.random.default_rng(spec["bootstrap"]).integers(n, size=(4000, n))
    tables = {
        k: np.array([mpc_stats._values(r) for r in rows]) for k, rows in data.items()
    }
    for name, rows in data.items():
        diff = mpc_stats._paired(tables[name], tables["m33"], draws)
        diff["relative_to"] = "m33"
        pulse = [r for r in rows if r["group"] == "pulse"]
        costs = [r["post_du"] for r in pulse if r["post_du"] is not None]
        reference = [r for r in data["m33"] if r["group"] == "pulse"]
        for k in ("hold45", "post_du"):
            if all(r[k] is not None for r in pulse + reference):
                delta = np.array(
                    [a[k] - b[k] for a, b in zip(pulse, reference, strict=True)]
                )
                blocks = delta.reshape(n, 2).mean(axis=1)
                bounds = np.percentile(blocks[draws].mean(axis=1), [2.5, 97.5])
                diff["effects"][k] = [float(blocks.mean()), *bounds.tolist()]
        result[name].update(
            vs_m33=diff,
            hold45=sum(r["hold45"] for r in pulse),
            post_du=fmean(costs) if len(costs) == len(pulse) else None,
            changes=sum(len(r.get("changes", ())) for r in rows),
        )
    ref = result["m33"]
    for name in ("relax", "edge"):
        item = result[name]
        a, b = item["all"], ref["all"]
        checks = dict(
            success=a["success"] > b["success"],
            v_over=a["v_over"] < b["v_over"],
            failure=a["failure"] == 0,
            recovered=a["recovered"] >= b["recovered"],
            hold45=item["hold45"] >= ref["hold45"],
            post_du=item["post_du"] is not None
            and ref["post_du"] is not None
            and item["post_du"] <= ref["post_du"],
        )
        for k in ("x_over", "theta_over", "omega_over", "speed_p95", "du_N"):
            checks[k] = a[k] is not None and b[k] is not None and a[k] <= b[k]
        item["issues"] = [k for k, ok in checks.items() if not ok]
    return result


def run(folder: Path, *, verify: bool, workers: int) -> dict:
    """在 folder 用 workers 个进程对照，verify 指定只读检查，返回各组配对结果。"""
    if not 1 <= workers <= 6:
        raise ValueError("进程数须在 1 到 6 之间")
    if verify:
        old._document(folder / "checksums.json", study._hashes(folder), True)
    elif folder.exists():
        raise FileExistsError(folder)
    files, params = stability_study.inputs()
    for source in (SPEC, Path(__file__)):
        files[source.relative_to(ROOT).as_posix()] = _digest(source)
    cfg = json.loads(SPEC.read_bytes())
    samples = plan(cfg)
    policy, a12 = baseline()
    manifest = old._manifest(samples, policy, cfg)
    manifest.update(
        sources=files,
        split="dev",
        methods=["g13", "m33", "relax", "edge"],
        guard=asdict(design()["g13"]),
        filters={"a12": asdict(a12)},
        parameters=params["m33"],
    )
    if not verify:
        folder.mkdir(parents=True, exist_ok=False)
    old._document(folder / "manifest.json", manifest, verify)
    data: dict[str, list[dict]] = {k: [] for k in ("g13", "m33", "relax", "edge")}
    with (
        ProcessPoolExecutor(workers) as pool,
        (folder / "episodes.jsonl").open(
            "r" if verify else "x", encoding="utf8", newline="\n"
        ) as dest,
    ):
        work = partial(compare, params=params)
        for sample, rows in zip(
            samples, pool.map(work, samples, chunksize=2), strict=True
        ):
            for row in rows:
                if row["case_id"] != sample.key:
                    raise ValueError("工况顺序不符")
                old._record(dest, row, verify)
                row.pop("trace")
                row.pop("extra", None)
                data[row["controller_id"]].append(row)
        if verify and dest.read(1):
            raise ValueError("逐拍记录有多余回合")
    report = summarize(data, samples, cfg["dev"])
    old._document(folder / "summary.json", report, verify)
    if not verify:
        old._document(folder / "checksums.json", study._hashes(folder), False)
    return report


def main() -> None:
    """无入参。读取命令行目录和进程数，完成开发复算或生成新记录。"""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path)
    mode.add_argument("--verify", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    report = run(
        args.verify or args.out, verify=args.verify is not None, workers=args.workers
    )
    print("完成配对工况", report["m33"]["all"]["n"])


if __name__ == "__main__":
    main()
