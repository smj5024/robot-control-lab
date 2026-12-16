"""只读复算 lab-v2.2 倒立摆超时、越界与局部反馈，无需训练依赖。"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from hashlib import sha256
from math import degrees, pi, radians
from pathlib import Path
from statistics import median

# 直接执行脚本时，优先使用同一仓库内的策略读取器，不依赖本机安装的版本。
ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from robot_control_lab.core import Controller, Vector  # noqa: E402
from robot_control_lab.inference import digest, load_policy  # noqa: E402
from robot_control_lab.models import make_controller  # noqa: E402
from robot_control_lab.study import WEIGHTS, _setup, verify  # noqa: E402

# 归档固定为 lab-v2.2 初版。重跑时推理耗时会改变，用同一任务清单逐拍核对。
EPISODES_SHA256 = "98aa454103ef5174e1cf5fbc677e4efaca6b623d3bfaff03302fa5bce11a7575"
TASK_SHA256 = "bb750fdf8b3f600b316220e24c5c2d460ca2bfce49b7ddaf64d4d84d2ee61f31"
LIMITS = (0.02, 0.05, radians(1), radians(5))
GROUPS = ("nominal", "noise", "parameters", "disturbance")


def read_rows(
    path: Path, task: dict, weights: Path = WEIGHTS
) -> tuple[list[dict], str]:
    """用 task 清单和 weights 权重目录核对 path 文件，返回回合列表和摘要。"""
    source = path / "episodes.jsonl" if path.is_dir() else path
    rows = []
    checksum = sha256()
    with source.open("rb") as file:
        for line in file:
            checksum.update(line)
            row = json.loads(line)
            if row["task"] == "cartpole":
                rows.append(row)
    if checksum.hexdigest() != EPISODES_SHA256:
        root = source.parent
        manifest = root / "manifest.json"
        if source.name != "episodes.jsonl" or not manifest.is_file():
            raise ValueError("非原版回合文件，请提供完整的 lab-v2.2 复验目录")
        tasks = json.loads(manifest.read_bytes())["tasks"]
        if "cartpole" not in tasks or digest(tasks["cartpole"]) != TASK_SHA256:
            raise ValueError("复验清单与 lab-v2.2 倒立摆正式工况不一致")
        verify(root, weights)
    expected = {
        (p["id"], c["group"], c["seed"])
        for p in task["controllers"]
        for c in task["cases"]
    }
    observed = {(r["controller_id"], r["scenario"], r["seed"]) for r in rows}
    if len(rows) != len(expected) or observed != expected:
        raise ValueError("倒立摆配对记录不完整")
    return rows, checksum.hexdigest()


def summarize(rows: list[dict]) -> dict:
    """统计 rows (同类回合列表) 的末段超限、越界类型及超时末帧绝对值中位数。"""
    late = [r for r in rows if r["status"] == "timeout"]
    blocked = []
    final = []
    for i, limit in enumerate(LIMITS):
        # 15 Hz 下至少半秒须连续满足 8 个控制拍末的四维真值条件。
        tails = [[abs(s["state_after"][i]) for s in r["trace"][-8:]] for r in late]
        blocked.append(sum(max(values) > limit for values in tails))
        if tails:
            value = median(values[-1] for values in tails)
            final.append(value if i < 2 else degrees(value))

    boundary: Counter[str] = Counter()
    for row in rows:
        if row["status"] == "failure":
            x, _, theta, _ = row["trace"][-1]["state_after"]
            cart = abs(x) > 2.4
            pole = abs(theta) > pi / 2
            if not (cart or pole):
                raise ValueError("发现非物理越界的失败，需单独检查")
            axis = "x" if cart else "theta"
            boundary["both" if cart and pole else axis] += 1

    inside = steps = 0
    for row in rows:
        for sample in row["trace"]:
            stable = all(
                abs(value) <= limit
                for value, limit in zip(sample["state_after"], LIMITS, strict=True)
            )
            if stable != sample["stable"]:
                raise ValueError("真实状态与稳定标志不一致")
            steps += 1
            inside += stable
    return {
        "outcomes": Counter(r["status"] for r in rows),
        "by_group": {
            key: Counter(r["status"] for r in rows if r["scenario"] == key)
            for key in GROUPS
        },
        "total_steps": steps,
        "inside_steps": inside,
        "timeout_violations": blocked,
        "timeout_abs_median_m_mps_deg_dps": final,
        "boundary": boundary,
    }


def probe(spec: dict, weights: Path) -> dict:
    """按 spec (策略清单) 与 weights (Path) 读取策略，返回推力与四维局部增益。"""
    name = spec["id"]
    actor: Controller
    result: dict[str, object] = {}
    if "parameters" in spec:
        actor = make_controller("cartpole", name, spec["parameters"])
    else:
        path = weights / f"cartpole-{name}.json"
        policy = load_policy(path)
        if policy.sha256 != spec["sha256"]:
            raise ValueError(f"{name} 与原评测权重不一致")
        data = json.loads(path.read_bytes())
        result["dev_successes"] = [item["successes"] for item in data["history"]]
        actor = policy

    def force(state: Vector) -> float:
        """输入 state (SI 制四维元组)，返回目标为零且重置后的首拍推力 (N)。"""
        actor.reset()
        return actor.act(state, (0.0, 0.0))[0]

    # 直接测量力对状态的导数，符号与采用 u = -K x 的 K 相反。
    step = 1e-5
    gain = []
    for i in range(4):
        delta = tuple(step if i == j else 0.0 for j in range(4))
        gain.append((force(delta) - force(tuple(-v for v in delta))) / (2 * step))
    static = [force((mm / 1000, 0.0, 0.0, 0.0)) for mm in range(-20, 21)]
    result.update(
        zero_n=static[20],
        static_grid_range_n=[min(static), max(static)],
        gain_si=gain,
        plus_minus_5_deg_n=[force((0.0, 0.0, radians(a), 0.0)) for a in (5, -5)],
    )
    return result


def diagnose(source: Path, weights: Path) -> dict:
    """读取 source 与 weights (Path，原记录和权重)，返回配对统计及静态诊断。"""
    manifest, _ = _setup(("cartpole",), True, weights)
    task = manifest["tasks"]["cartpole"]
    if digest(task) != TASK_SHA256:
        raise ValueError("倒立摆配置或权重与 lab-v2.2 不一致")
    rows, checksum = read_rows(source, task, weights)
    return {
        "episodes_sha256": checksum,
        "methods": {
            name: summarize(
                [r for r in rows if r["controller_id"].split("-")[0] == name]
            )
            for name in ("pid", "lqr", "ppo", "sac")
        },
        "controllers": {
            spec["id"]: {
                **probe(spec, weights),
                **summarize([r for r in rows if r["controller_id"] == spec["id"]]),
            }
            for spec in task["controllers"]
        },
    }


def main() -> None:
    """从命令行读取路径，在标准输出打印 JSON，不写文件。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="复验目录或原始 episodes.jsonl")
    parser.add_argument("--weights", type=Path, default=WEIGHTS)
    args = parser.parse_args()
    print(json.dumps(diagnose(args.source, args.weights), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
