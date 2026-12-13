"""从倒立摆旧记录诊断超时，在新版开发集单独比较观测与补偿方案。"""

from __future__ import annotations

import argparse
import json
from collections import Counter, deque
from dataclasses import asdict, replace
from math import ceil, degrees, isclose
from pathlib import Path
from statistics import fmean

from harness.benchmarks import cartpole as v1
from harness.study import verify

from .cases import Scenario, build_cases
from .controls import LowPass, ResidualController
from .core import Controller, Estimator
from .inference import FrozenPolicy, Layout, digest, load_policy
from .linear import KalmanFilter, StateSpace
from .metrics import rms
from .models import make_controller, make_plant
from .models.cartpole import CartPole
from .simulation import Simulator
from .study import encode, episode

# 固定旧试跑的六个快照，不能悄悄替换为后续训练结果。
TRIAL_SHA = "2b38d472641e89ead5bf831c4507e3350e4978546f9748e30cfdb29c06416cf1"
DEV_SHA = "d4a3a04c7d29513c650562f2622b831319be29a50bf0a5fae42cc37077b26439"
ALPHA = 0.8
SCALE = 0.05


def _state(snapshot: dict) -> v1.State:
    """从 snapshot (旧轨迹字典) 读取位置、车速、杆角及角速度的 SI 制元组。"""
    return snapshot["x"], snapshot["v"], snapshot["theta"], snapshot["omega"]


def diagnose(row: dict) -> dict:
    """用 row (旧版无外扰回合字典) 的实加推力还原末段真值，返回各轴超限步数。"""
    window: deque[v1.State] = deque(maxlen=v1.DWELL_STEPS)
    state = _state(row["initial_state"])
    dwell = 0
    for item in row["trace"]:
        if item["disturbance"]:
            raise ValueError("只分析无外扰的带噪记录")
        # 每个控制拍有 50 个物理步，最后 375 步不能用末帧或 8 拍近似。
        for _ in range(v1.SUBSTEPS):
            state = v1._rk4(state, item["applied_action"])
            window.append(state)
            dwell = dwell + 1 if v1.is_in_stable_band(state) else 0
        saved = item["state_after"]
        if not all(
            isclose(a, b, abs_tol=1e-12)
            for a, b in zip(state, _state(saved), strict=True)
        ) or not isclose(saved["stable_dwell_s"], dwell / v1.PHYSICS_HZ):
            raise ValueError("存档状态或稳定计时与实加推力不符")
        state = _state(saved)
    expected = "success" if dwell >= v1.DWELL_STEPS else "timeout"
    if len(row["trace"]) * v1.SUBSTEPS != v1.HORIZON_STEPS or row["status"] != expected:
        raise ValueError("历史时长或判定不符")
    blocked = {
        name: sum(abs(s[i]) > v1.STABLE_LIMITS[i] for s in window)
        for i, name in enumerate(v1.FIELDS)
    }
    return {
        "controller_id": row["controller_id"],
        "seed": row["seed"],
        "status": expected,
        "dwell_s": dwell / v1.PHYSICS_HZ,
        "outside_steps": blocked,
        "saturated_steps": sum(
            abs(step["requested_action"]) > v1.FORCE_LIMIT for step in row["trace"]
        ),
    }


def history(folder: Path) -> dict:
    """核对 folder (Path，v1 存档目录)，返回超时原因和噪声对推力的即时影响。"""
    verify(folder)
    protocol = json.loads((folder / "manifest.json").read_bytes())["protocol"]
    gain = protocol["controllers"]["lqr"]["gain"]
    checksums = json.loads((folder / "checksums.json").read_bytes())
    with (folder / "episodes.jsonl").open(encoding="utf-8") as source:
        rows = [
            r
            for line in source
            if (r := json.loads(line))["scenario"] == "noisy-upright"
        ]
    policies = ("lqr", "pid", "ppo-seed11", "ppo-seed22", "ppo-seed33")
    pairs = {(r["controller_id"], r["seed"]) for r in rows}
    if (
        pairs != {(p, s) for p in policies for s in range(1001, 1007)}
        or len(rows) != 30
    ):
        raise ValueError("需要 benchmark-v1 的 30 条配对带噪记录")
    # 固定每拍真实状态，线性反馈对测量误差的直接响应恰为 -K n。
    noise = [
        s["noise"] for r in rows if r["controller_id"] == "lqr" for s in r["trace"]
    ]
    records = [diagnose(row) for row in rows]
    late = [row for row in records if row["status"] == "timeout"]
    return {
        "files": checksums,
        "records": records,
        "timeouts": len(late),
        "timeout_inside_at_end": sum(r["dwell_s"] > 0 for r in late),
        "blocked": {
            key: sum(r["outside_steps"][key] > 0 for r in late) for key in v1.FIELDS
        },
        "lqr_noise_force_rms_n": rms(
            -sum(k * n for k, n in zip(gain, sample, strict=True)) for sample in noise
        ),
        "lqr_component_rms_n": {
            key: rms(gain[i] * sample[i] for sample in noise)
            for i, key in enumerate(v1.FIELDS)
        },
    }


def snapshots(folder: Path) -> dict[str, FrozenPolicy]:
    """读取 folder (Path) 的六个旧版 4096 步策略，返回按方法和训练种子索引的字典。"""
    plant = make_plant("cartpole")
    layout = Layout(plant.states, plant.targets, plant.actions)
    policies = {}
    for method in ("ppo", "sac"):
        for seed in (11, 22, 33):
            label = f"{method}-{seed}"
            policy = load_policy(folder / f"cartpole-{label}.json")
            identity = policy.task, policy.method, policy.seed, policy.steps
            if identity != ("cartpole", method, seed, 4096) or policy.layout != layout:
                raise ValueError(f"{label} 的模型、算法、种子、预算或通道有误")
            policies[label] = policy
    if digest({k: p.sha256 for k, p in policies.items()}) != TRIAL_SHA:
        raise ValueError("需要原 4096 步试跑的六个快照")
    return policies


def _kalman() -> KalmanFilter:
    """返回以标称直立模型为先验的卡尔曼滤波器，状态单位为 m、m/s、rad、rad/s。"""
    import numpy as np

    a, b = v1.linear_model()
    model = StateSpace(a, [(u,) for u in b]).discrete(1 / v1.CONTROL_HZ)
    # 使用标称全量程估算传感误差，不读取真实初态、物理偏差或当拍随机值。
    sigma = [0.0015 * (c.high - c.low) for c in make_plant("cartpole").states]
    q = np.diag(np.square([0.0002, 0.003, 0.0004, 0.006]))
    r = np.diag(np.square(sigma))
    identity = np.eye(4).tolist()
    return KalmanFilter(model, identity, q.tolist(), r.tolist(), (0.0,) * 4, identity)


def setup(case: Scenario, mode: str) -> Simulator:
    """由 case (开发集带噪工况) 和 mode (str，单因素名称) 创建独立仿真器。"""
    if (case.split, case.task, case.group) != ("dev", "cartpole", "noise"):
        raise ValueError("只允许在倒立摆开发集噪声组派生对照")
    clean = replace(case, noise=0.0)
    conditions = {
        "clean": clean,
        "bias": replace(clean, bias=0.0003),
        "sensor_delay": replace(clean, sensor_delay=1),
        "actuator_delay": replace(clean, actuator_delay=1),
        "length": clean,
        "raw": case,
        "lowpass": case,
        "kalman": case,
    }
    if mode not in conditions:
        raise ValueError("未知的观测或物理条件")
    estimator: Estimator | None = None
    plant = None
    if mode == "length":
        plant = CartPole(case.variant, case.scale, length_scale=case.scale + 0.12)
    elif mode == "lowpass":
        estimator = LowPass(ALPHA)
    elif mode == "kalman":
        estimator = _kalman()
    return Simulator(conditions[mode], plant=plant, estimator=estimator)


def development_stats(rows: list[dict]) -> dict:
    """汇总 rows (同方案开发回合列表)，返回计数和整组跑满时长的诊断均值。"""
    counts = Counter(row["status"] for row in rows)
    if counts["failure"]:
        # 越界回合时长不同，整组停止比较均值，仍保留每条轨迹的原始结果。
        return {"counts": dict(counts)}
    errors = []
    outside: Counter[str] = Counter()
    hold = ceil(0.5 * v1.CONTROL_HZ)
    for row in rows:
        # 当拍观测对应施力前的状态，不应和施力后的位置或角度直接相减。
        truth = row["initial_state"]
        angle_errors = []
        for step in row["trace"]:
            angle_errors.append(step["observation"][2] - truth[2])
            truth = step["state_after"]
        errors.append(degrees(rms(angle_errors)))
        tail = row["trace"][-hold:]
        for i, name in enumerate(v1.FIELDS):
            limit = v1.STABLE_LIMITS[i]
            if any(abs(step["state_after"][i]) > limit for step in tail):
                outside[name] += 1
    return {
        "counts": dict(counts),
        "outside": dict(outside),
        "estimate_rmse_deg": fmean(errors),
        "slew_rms_n_per_s": fmean(row["metrics"]["slew_rms"] for row in rows),
        "effort_n2_s": fmean(row["metrics"]["effort"] for row in rows),
    }


def run(history_dir: Path, weights: Path, out: Path) -> dict:
    """用 history_dir 和 weights (Path，旧记录和策略目录) 进行诊断。

    写入 out (Path，新目录) 的逐拍数据及汇总，返回汇总字典。
    """
    historical = history(history_dir)
    policies = snapshots(weights)
    cases = [c for c in build_cases("cartpole", "dev") if c.group == "noise"]
    if digest({"cases": [asdict(c) for c in cases]}) != DEV_SHA:
        raise ValueError("开发集噪声分组已变动，请复核单因素对照")
    modes = (
        "raw",
        "kalman",
        "lowpass",
        "clean",
        "bias",
        "sensor_delay",
        "actuator_delay",
        "length",
    )
    results: dict[str, dict] = {}
    out.mkdir(parents=True, exist_ok=False)
    with (out / "dev.jsonl").open("x", encoding="utf-8") as file:
        for name in ("pid", "lqr", *policies):
            actor: Controller
            if name in policies:
                actor = ResidualController(
                    make_controller("cartpole", "lqr"), policies[name], SCALE
                )
                label = f"lqr+{name}"
            else:
                actor = make_controller("cartpole", name)
                label = name
            for mode in ("raw", "kalman") if name in policies else modes:
                group = []
                for case in cases:
                    sim = setup(case, mode)
                    row = episode(sim, actor, label)
                    row["mode"] = mode
                    row["case"] = asdict(sim.case)
                    row["length_scale"] = (
                        case.scale + 0.12 if mode == "length" else case.scale
                    )
                    file.write(encode(row) + "\n")
                    group.append(row)
                    if row["reason"].startswith("policy_"):
                        raise RuntimeError(f"{label} 运行异常，已保留失败记录")
                results[f"{label}/{mode}"] = development_stats(group)
    summary = {
        "benchmark-v1": historical,
        "trial_policies": {k: p.sha256 for k, p in policies.items()},
        "lowpass_alpha": ALPHA,
        "residual_scale": SCALE,
        "dev_noise_sha256": DEV_SHA,
        "dev": results,
    }
    (out / "summary.json").write_text(encode(summary), encoding="utf-8")
    return summary


def main() -> None:
    """从命令行读取目录并输出开发集计数，无返回值。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--history", type=Path, required=True)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    results = run(args.history, args.weights, args.out)["dev"]
    print(encode({name: result["counts"] for name, result in results.items()}))


if __name__ == "__main__":
    main()
