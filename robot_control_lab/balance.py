"""全状态倒立摆对照与保留集复验，沿用 v2.2 的物理模型与公共计分。"""

from __future__ import annotations

import json
from collections.abc import Callable, Iterator, Sequence
from dataclasses import asdict, dataclass, replace
from hashlib import sha256
from math import isfinite, radians
from pathlib import Path
from typing import Any

from . import study
from .cases import Scenario, build_cases
from .core import Controller, Vector
from .inference import FrozenPolicy, Layout, digest, policy_from_data
from .metrics import measure
from .models.cartpole import CartPole
from .simulation import Simulator
from .study import encode

WEIGHTS = Path(__file__).parent / "balance_weights"
PROTOCOL = "lab-v2.3"
ANGLES = (6, -6, 9, -9, 14, -14)
RATES = {"ppo": "medium", "sac": "head"}
Factory = Callable[[], Controller]


@dataclass(frozen=True)
class UnseenCartPole(CartPole):
    """只改变初态。variant 选择六个新角度，质量和杆长仍由 scale 决定。"""

    @property
    def initial(self) -> Vector:
        """返回位置、速度、杆角、角速度的初始元组，采用 SI 单位。"""
        return 0.0, 0.0, radians(ANGLES[self.variant]), 0.0


def reserved_cases() -> tuple[Scenario, ...]:
    """返回独立保留的 24 个倒立摆工况，物理条件和判定与旧组对应。"""
    return tuple(
        replace(case, seed=case.seed + 10000)
        for case in build_cases("cartpole", "test")
    )


def load_balance(method: str, seed: int, folder: Path = WEIGHTS) -> FrozenPolicy:
    """按算法名和整数种子加载已登记的确定性策略，folder 为权重目录。"""
    return _registered(method, seed, folder)[0]


def _registered(method: str, seed: int, folder: Path) -> tuple[FrozenPolicy, dict]:
    """按算法名、种子及权重目录核对训练与选模，返回策略和清单条目。"""
    if method not in RATES or type(seed) is not int or seed not in study.SEEDS:
        raise ValueError("未知的倒立摆算法或种子")
    raw = (folder / f"cartpole-{method}-{seed}.json").read_bytes()
    data = json.loads(raw)
    try:
        policy = policy_from_data(data)
        history = data["history"]
        checkpoints = list(range(2048, 32769, 2048))
        if [r["step"] for r in history] != checkpoints or any(
            type(r["step"]) is not int
            or type(r["successes"]) is not int
            or not 0 <= r["successes"] <= 24
            or not isfinite(r["error"])
            or r["error"] < 0
            for r in history
        ):
            raise ValueError("倒立摆开发检查点无效")
        best = max(history, key=lambda r: (r["successes"], -r["error"]))
        elapsed = data["training_seconds"]
        if not isfinite(elapsed) or elapsed <= 0:
            raise ValueError("训练时间无效")
    except (AttributeError, TypeError, KeyError, OverflowError) as exc:
        raise ValueError("策略文件或检查点字段无效") from exc
    cases = {
        part: [asdict(c) for c in build_cases("cartpole", part)]
        for part in ("train", "dev")
    }
    layout = Layout(CartPole.states, CartPole.targets, CartPole.actions)
    if (
        (policy.task, policy.method, policy.seed) != ("cartpole", method, seed)
        or policy.layout != layout
        or policy.steps != 32768
        or data.get("cases_sha256") != digest(cases)
        or policy.selected_step != best["step"]
        or data.get("objective") != "balance-v1"
        or data.get("profile") != "lqr"
        or data.get("rate") != RATES[method]
        or [len(layer.bias) for layer in policy.layers] != [32, 32, 1]
        or any(any(layer.bias) for layer in policy.layers)
    ):
        raise ValueError("倒立摆训练配置、选模或零点约束不符")
    return policy, {
        "id": f"{method}-{seed}",
        "bytes": len(raw),
        "sha256": policy.sha256,
        "file_sha256": sha256(raw).hexdigest(),
        "training_seconds": elapsed,
        "selected_step": policy.selected_step,
        "objective": "balance-v1",
        "profile": "lqr",
        "rate": RATES[method],
    }


def _plan(
    tasks: Sequence[str], holdout: bool, folder: Path
) -> tuple[dict, dict[str, dict[str, Factory]]]:
    """登记任务列表、保留集开关和权重目录，返回清单和策略构造器。"""
    if holdout and tuple(tasks) != ("cartpole",):
        raise ValueError("本轮保留集仅适用于倒立摆")
    # 其他三种任务继续用原快照，旧倒立摆只在保留集上作为配对参照。
    manifest, factories = study._setup(tasks, True, study.WEIGHTS)
    manifest["protocol"] = PROTOCOL
    if "cartpole" not in tasks:
        return manifest, factories
    spec = manifest["tasks"]["cartpole"]
    pool = factories["cartpole"]
    old = spec["controllers"][2:]
    spec["controllers"] = spec["controllers"][:2]
    for method in RATES:
        for seed in study.SEEDS:
            policy, info = _registered(method, seed, folder)
            name = info["id"]
            if holdout:
                pool["v22-" + name] = pool[name]
            pool[name] = study._snapshot_factory(policy)
            spec["controllers"].append(info)
    if holdout:
        manifest["split"] = "holdout"
        spec["cases"] = [asdict(c) for c in reserved_cases()]
        spec["angles_deg"] = ANGLES
        spec["controllers"].extend(
            {**entry, "id": "v22-" + entry["id"]} for entry in old
        )
    return manifest, factories


def _episodes(
    manifest: dict, factories: dict[str, dict[str, Factory]]
) -> Iterator[dict]:
    """按清单 manifest 和构造器 factories 顺序逐回合执行，产出完整记录。"""
    for task in sorted(manifest["tasks"]):
        spec = manifest["tasks"][task]
        for raw in spec["cases"]:
            case = Scenario(**raw)
            plant = None
            if manifest["split"] == "holdout":
                plant = UnseenCartPole(case.variant, case.scale)
            for entry in spec["controllers"]:
                name = entry["id"]
                sim = Simulator(case, plant=plant)
                yield study.episode(sim, factories[task][name](), name)


def evaluate(
    output: Path, tasks: Sequence[str], *, holdout: bool = False, folder: Path = WEIGHTS
) -> dict:
    """把任务列表的配对记录写入新目录 output，返回公共汇总字典。

    holdout (bool) 启用保留集，folder (Path) 只替换新版倒立摆策略。
    """
    manifest, factories = _plan(tasks, holdout, folder)
    output.mkdir(parents=True, exist_ok=False)
    (output / "manifest.json").write_text(encode(manifest), encoding="utf8")
    rows = []
    with (output / "episodes.jsonl").open("x", encoding="utf8") as stream:
        for record in _episodes(manifest, factories):
            stream.write(encode(record) + "\n")
            record.pop("trace")
            rows.append(record)
    totals = study._summary(rows)
    (output / "summary.json").write_text(encode(totals), encoding="utf8")
    (output / "checksums.json").write_text(
        encode(study._hashes(output)), encoding="utf8"
    )
    return totals


def verify(output: Path, folder: Path = WEIGHTS) -> dict:
    """用 folder 中的冻结策略对 output 重放，逐拍对照并返回复算汇总。"""
    if json.loads((output / "checksums.json").read_bytes()) != study._hashes(output):
        raise ValueError("记录摘要不符")
    recorded = json.loads((output / "manifest.json").read_bytes())
    manifest, factories = _plan(
        tuple(recorded["tasks"]), recorded["split"] == "holdout", folder
    )
    if encode(manifest) != encode(recorded):
        raise ValueError("实验工况或策略已变更")
    rows: list[dict[str, Any]] = []
    with (output / "episodes.jsonl").open(encoding="utf8") as stream:
        for line, replay in zip(stream, _episodes(manifest, factories), strict=True):
            record = json.loads(line)
            trace = replay["trace"]
            for observed, step in zip(record["trace"], trace, strict=True):
                timing = observed["inference_ns"]
                if type(timing) is not int or timing < 0:
                    raise ValueError("推理耗时无效")
                step["inference_ns"] = timing
            dt = manifest["tasks"][replay["task"]]["dt"]
            replay["metrics"] = measure(replay["task"], trace, dt)
            if encode(replay) != encode(record):
                raise ValueError("回合与独立复算不一致")
            replay.pop("trace")
            rows.append(replay)
    totals = study._summary(rows)
    if encode(totals) != (output / "summary.json").read_text(encoding="utf8"):
        raise ValueError("汇总与逐拍记录不符")
    return totals
