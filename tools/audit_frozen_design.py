"""独立核对正式实验和冻结的 benchmark-v1 设计。"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
from pathlib import Path

SEEDS = range(1001, 1007)
CLASSES = ("small-tilt", "large-tilt", "noisy-upright", "impulse-disturbance")
FIELDS = ("x", "v", "theta", "omega")
EXPECTED_CONTROLLERS = {
    "pid": ("traditional", "pid", None, "cascade-v1"),
    "lqr": ("traditional", "lqr", None, "lesson-v1"),
    **{
        f"ppo-seed{s}": ("rl", "ppo-mlp-v1", s, f"ppo-mlp-v1-seed{s}")
        for s in (11, 22, 33)
    },
}
NOISE_SD = (0.004, 0.015, math.radians(0.35), math.radians(1.5))


def require(ok, message):
    """检查 ok (bool)，不成立时按 message (str) 报错，通过则返回 None。"""
    if not ok:
        raise ValueError(message)


def numbers_match(values, expected):
    """比较 values 和 expected (数值序列) 的长度与逐项误差，返回 bool。"""
    return len(values) == len(expected) and all(
        type(a) in (int, float) and math.isclose(a, b, rel_tol=1e-13, abs_tol=1e-14)
        for a, b in zip(values, expected, strict=True)
    )


def frozen_values(scenario, seed):
    """根据 scenario (str)、seed (int) 返回初态、噪声尺度、脉冲值的元组。"""
    pair = (seed - 1001) // 2
    sign = 1 if seed % 2 else -1
    x = 0.0
    noise_scale = 0.0
    pulse = 0.0
    if scenario == "small-tilt":
        deg = sign * (4, 7, 10)[pair]
    elif scenario == "large-tilt":
        deg = sign * (16, 20, 24)[pair]
    elif scenario == "noisy-upright":
        x = sign * (0.04, -0.06, 0.08)[pair]
        deg = sign * (2, 3.5, 5)[pair]
        noise_scale = (0.75, 1.0, 1.25)[pair]
    else:
        deg = 0.0
        pulse = sign * (3, 4.5, 6)[pair]
    return (x, 0.0, math.radians(deg), 0.0), noise_scale, pulse


def check_design(manifest):
    """按 manifest (清单字典) 核对冻结参数，返回工况索引和可匹配的高斯算法集合。"""
    require(manifest["purpose"] == "comparison", "expected a formal comparison")
    proto = manifest["protocol"]
    require(
        (proto["id"], proto["revision"])
        == ("cartpole-upright-comparison", "benchmark-v1"),
        "incorrect formal protocol identity",
    )
    require(
        proto.get("report_recovery_events") is True,
        "missing required recovery-event breakdown",
    )
    controls = {
        c["id"]: (c["family"], c["method"], c["training_seed"], c["revision"])
        for c in manifest["controllers"]
    }
    require(
        len(manifest["controllers"]) == 5 and controls == EXPECTED_CONTROLLERS,
        f"wrong, missing or duplicate baselines/policies: {controls}",
    )
    dev = [(c["scenario"], c["seed"]) for c in manifest["development_cases"]]
    require(
        len(dev) == 16
        and set(dev)
        == {("dev-" + name, seed) for name in CLASSES for seed in range(201, 205)},
        "incorrect registered development cases",
    )
    cases = {(c["scenario"], c["seed"]): c for c in manifest["cases"]}
    require(
        len(manifest["cases"]) == 24
        and set(cases) == {(s, n) for s in CLASSES for n in SEEDS},
        "wrong or duplicate evaluation cases",
    )

    # 协议指定使用 Python random.Random(seed) 的高斯采样，
    # 两种标准高斯算法均允许，但全程应使用同一种。
    algorithms = {"gauss", "normalvariate"}
    for (s, n), c in cases.items():
        initial, scale, pulse = frozen_values(s, n)
        require(
            numbers_match(c["initial_state"], initial),
            f"incorrect initial state for {s}/{n}",
        )
        require(len(c["inputs"]) == 90, f"wrong schedule length for {s}/{n}")
        rng = {name: getattr(random.Random(n), name) for name in algorithms}
        for i, row in enumerate(c["inputs"]):
            expected_force = (pulse,) if pulse and 30 <= i < 33 else ()
            require(
                numbers_match(row["disturbance"], expected_force),
                f"wrong force for {s}/{n}/{i}",
            )
            if scale:
                algorithms = {
                    name
                    for name in algorithms
                    if numbers_match(
                        row["noise"], [rng[name](0, sd * scale) for sd in NOISE_SD]
                    )
                }
                require(
                    algorithms,
                    "noise stream fails both specified-language "
                    f"Gaussian algorithms at {s}/{n}/{i}",
                )
            else:
                require(
                    row["noise"] == [] or numbers_match(row["noise"], (0, 0, 0, 0)),
                    f"unexpected noise at {s}/{n}/{i}",
                )
    return cases, algorithms


def check_episodes(root, manifest, cases):
    """传入 root (实验目录 Path)、manifest (字典)、cases (工况索引字典)，
    检查配对组合、逐拍输入和恢复分类，返回控制拍总数 int。
    """
    seen = set()
    exposures = {}
    ticks = 0
    with (root / "episodes.jsonl").open(encoding="utf-8") as f:
        for line in f:
            e = json.loads(line)
            s, n, c = e["scenario"], e["seed"], e["controller_id"]
            require(
                (s, n) in cases and c in EXPECTED_CONTROLLERS and (s, n, c) not in seen,
                f"unregistered or repeated episode {s}/{n}/{c}",
            )
            seen.add((s, n, c))
            case = cases[s, n]
            require(
                numbers_match(
                    [e["initial_state"][k] for k in FIELDS], case["initial_state"]
                ),
                f"episode omitted registered initial state {s}/{n}/{c}",
            )
            require(len(e["trace"]) <= 90, "episode exceeds scheduled horizon")
            had_pulse = False
            for i, r in enumerate(e["trace"]):
                expected = case["inputs"][i]
                require(
                    r["step"] == i
                    and r["disturbance"] == expected["disturbance"]
                    and r["noise"] == expected["noise"],
                    f"paired controller schedule mismatch {s}/{n}/{c}/{i}",
                )
                had_pulse |= (
                    bool(any(expected["disturbance"])) and r["state_after"] is not None
                )
                ticks += 1
            event = exposures.setdefault(
                (s, c),
                dict(no_event=0, disturbed_episodes=0, recovered=0, unrecovered=0),
            )
            key = "disturbed_episodes" if had_pulse else "no_event"
            event[key] += 1
            if had_pulse:
                event[
                    "unrecovered"
                    if e["metrics"]["recovery_time"] is None
                    else "recovered"
                ] += 1
            else:
                require(
                    e["metrics"]["recovery_time"] is None,
                    "no-event episode with a recovery",
                )
    require(
        seen == {(s, n, c) for s, n in cases for c in EXPECTED_CONTROLLERS},
        "incomplete 24 by 5 cross-product",
    )
    summary = json.loads((root / "summary.json").read_bytes())
    for row in summary["by_controller"]:
        event = exposures[row["scenario"], row["controller_id"]]
        rate = (
            event["unrecovered"] / event["disturbed_episodes"]
            if event["disturbed_episodes"]
            else None
        )
        observed = row["recovery_events"]
        require(
            all(observed[k] == v for k, v in event.items())
            and (observed["unrecovered_rate"] == rate),
            "incorrect recovery event counts for "
            f"{row['scenario']}/{row['controller_id']}",
        )
    return ticks


def main():
    """从命令行读取正式实验目录并写入设计审计结果，返回 None。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    manifest_bytes = (args.run / "manifest.json").read_bytes()
    m = json.loads(manifest_bytes)
    cases, alg = check_design(m)
    count = check_episodes(args.run, m, cases)
    verdict = {
        "result": "pass",
        "protocol": "benchmark-v1",
        "manifest_sha256": hashlib.sha256(manifest_bytes).hexdigest(),
        "cases": len(cases),
        "development_cases": len(m["development_cases"]),
        "registered_controllers": sorted(EXPECTED_CONTROLLERS),
        "paired_episodes": len(cases) * len(EXPECTED_CONTROLLERS),
        "registered_control_inputs": 90 * len(cases),
        "observed_control_updates_checked": count,
        "noise_algorithm": sorted(alg),
        "training_seeds": [11, 22, 33],
        "evaluation_seeds": list(SEEDS),
        "recovery_exposure_aggregates_checked": 20,
    }
    with args.out.open("x", encoding="utf-8") as f:
        json.dump(verdict, f, indent=2, allow_nan=False)
        f.write("\n")
    print(json.dumps(verdict))


if __name__ == "__main__":
    main()
