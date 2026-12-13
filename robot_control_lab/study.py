"""多模型对照。先验证策略和实验输入，再运行完整的配对回合。"""

from __future__ import annotations

import json
from collections import Counter
from collections.abc import Callable, Sequence
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path
from statistics import fmean
from time import perf_counter_ns
from typing import Any

from .cases import GROUPS, TASKS, Scenario, build_cases
from .core import Controller, Metric
from .inference import Layout, digest, policy_from_data
from .metrics import measure
from .models import defaults, make_controller, make_plant, methods
from .simulation import Simulator, vector

WEIGHTS = Path(__file__).parent / "weights"
SEEDS = (11, 22, 33)
RECORDS = ("manifest.json", "episodes.jsonl", "summary.json")


def encode(record: Any) -> str:
    """把实验记录转为稳定的 UTF-8 JSON 文本，拒绝非有限数。"""
    return json.dumps(record, ensure_ascii=False, sort_keys=True, allow_nan=False)


def episode(
    sim: Simulator, policy: Controller, name: str, metric: Metric | None = None
) -> dict:
    """在仿真器 sim 上执行一次命名策略，可用 metric 补充指标，返回逐拍记录。"""
    obs, target = sim.reset()
    initial = sim.state
    trace = []
    status = "failure"
    reason = "reset"
    try:
        policy.reset()
    except Exception as exc:
        reason = "policy_reset_error: " + type(exc).__name__
    else:
        while not sim.done:
            raw = sim.measurement
            start = perf_counter_ns()
            try:
                command = vector(policy.act(obs, target), len(sim.plant.actions))
            except Exception as exc:
                reason = "policy_action_error: " + type(exc).__name__
                break
            elapsed = perf_counter_ns() - start
            result = sim.step(command)
            trace.append(
                {
                    "step": sim.index - 1,
                    "time_s": sim.plant.dt * sim.index,
                    "measurement": raw,
                    "observation": obs,
                    "target": target,
                    "next_target": result.target,
                    "requested": command,
                    "applied": result.applied,
                    "saturated": sim.actuator.saturated,
                    "pulse": result.disturbance,
                    "state_after": result.state,
                    "error": result.error,
                    "stable": sim.dwell > 0,
                    "inference_ns": elapsed,
                }
            )
            obs, target = result.observation, result.target
            if result.terminated:
                reason = "out_of_bounds"
            elif result.truncated:
                status = "success" if result.success else "timeout"
                reason = "stable_at_horizon" if result.success else "step_limit"
    metrics = measure(sim.case.task, trace, sim.plant.dt)
    if metric is not None:
        extra = metric(trace)
        if metrics.keys() & extra.keys():
            raise ValueError("自定义指标不能覆盖公共评分")
        metrics.update(extra)
    return {
        "task": sim.case.task,
        "scenario": sim.case.group,
        "seed": sim.case.seed,
        "controller_id": name,
        "initial_state": initial,
        "status": status,
        "reason": reason,
        "metrics": metrics,
        "trace": trace,
    }


def _factory(task: str, method: str) -> Callable[[], Controller]:
    """根据任务名与方法名返回按回合初始化的标称控制器工厂。"""

    def build() -> Controller:
        """创建新实例，避免积分跨回合泄漏。"""
        return make_controller(task, method)

    return build


def _load(
    task: str, method: str, seed: int, folder: Path, budget: int = 32768
) -> tuple[Controller, dict]:
    """核验单个训练种子、工况、选模和通道，返回冻结策略及其文件摘要。"""
    path = folder / f"{task}-{method}-{seed}.json"
    raw = path.read_bytes()
    data = json.loads(raw)
    policy = policy_from_data(data)
    plant = make_plant(task)
    cases_hash = digest(
        {
            part: [asdict(c) for c in build_cases(task, part)]
            for part in ("train", "dev")
        }
    )
    expected = (
        task,
        method,
        seed,
        budget,
        Layout(plant.states, plant.targets, plant.actions),
    )
    if (
        policy.task,
        policy.method,
        policy.seed,
        policy.steps,
        policy.layout,
    ) != expected:
        raise ValueError(f"{path.name} 的任务、种子、预算或量程与登记不符")
    history = data["history"]
    checkpoints = [budget * i // 4 for i in (1, 2, 3, 4)]
    if (
        data["cases_sha256"] != cases_hash
        or [r["step"] for r in history] != checkpoints
    ):
        raise ValueError("开发工况或检查点与登记不符")
    best = max(history, key=lambda r: (r["successes"], -r["error"]))
    if policy.selected_step != best["step"]:
        raise ValueError("开发集选模顺序不符")
    return policy, {
        "id": f"{method}-{seed}",
        "sha256": policy.sha256,
        "file_sha256": sha256(raw).hexdigest(),
        "bytes": len(raw),
        "training_seconds": data["training_seconds"],
        "selected_step": best["step"],
    }


def _snapshot_factory(actor: Controller) -> Callable[[], Controller]:
    """绑定已验证的无状态网络 actor，返回可按回合调用的构造器。"""
    return lambda: actor


def _setup(tasks: Sequence[str], formal: bool, folder: Path) -> tuple[dict, dict]:
    """按任务名列表、正式标记和权重目录登记工况和策略，返回清单与构造器。"""
    if not tasks or len(set(tasks)) != len(tasks) or not set(tasks) <= set(TASKS):
        raise ValueError("请选择非空、无重复的已登记任务")
    manifest: dict[str, Any] = {
        "schema_version": 2,
        "protocol": "lab-v2.2",
        "split": "test" if formal else "dev",
        "tasks": {},
    }
    factories: dict[str, dict[str, Callable[[], Controller]]] = {}
    for task in tasks:
        plant = make_plant(task)
        factories[task] = {m: _factory(task, m) for m in methods(task)}
        strategies = [{"id": m, "parameters": defaults(task, m)} for m in methods(task)]
        if formal:
            for method in ("ppo", "sac"):
                for seed in SEEDS:
                    frozen, info = _load(task, method, seed, folder)
                    strategies.append(info)
                    # 快照为不可变网络，采用无状态确定性推理。
                    factories[task][info["id"]] = _snapshot_factory(frozen)
        manifest["tasks"][task] = {
            "layout": asdict(Layout(plant.states, plant.targets, plant.actions)),
            "dt": plant.dt,
            "steps": plant.steps,
            "tolerance": plant.tolerance,
            "controllers": strategies,
            "cases": [asdict(c) for c in build_cases(task, manifest["split"])],
        }
    return manifest, factories


def _summary(rows: list[dict]) -> dict:
    """按模型、工况和控制器汇总所有结局，误差和开销仅在成功回合求均值。"""
    table = []
    pairs = []
    for task in sorted({r["task"] for r in rows}):
        for group in ("all", *GROUPS):
            sample = [
                r
                for r in rows
                if r["task"] == task and (group == "all" or r["scenario"] == group)
            ]
            by_method: dict[str, dict[int, dict]] = {}
            for row in sample:
                by_method.setdefault(row["controller_id"], {})[row["seed"]] = row
            for name, results in by_method.items():
                counts = Counter(r["status"] for r in results.values())
                scores = [
                    r["metrics"] for r in results.values() if r["status"] == "success"
                ]
                means = {}
                for key in sorted({k for s in scores for k in s}):
                    values = [s[key] for s in scores if s.get(key) is not None]
                    means[key] = {
                        "n": len(values),
                        "mean": fmean(values) if values else None,
                    }
                table.append(
                    {
                        "task": task,
                        "group": group,
                        "controller": name,
                        "n": len(results),
                        "success": counts["success"],
                        "failure": counts["failure"],
                        "timeout": counts["timeout"],
                        "success_metrics": means,
                    }
                )
                for baseline in methods(task):
                    if name == baseline:
                        continue
                    base = by_method[baseline]
                    shared = [
                        i
                        for i, r in results.items()
                        if r["status"] == "success" and base[i]["status"] == "success"
                    ]
                    diff = {
                        k: fmean(
                            results[i]["metrics"][k] - base[i]["metrics"][k]
                            for i in shared
                        )
                        if shared
                        else None
                        for k in ("rmse", "effort")
                    }
                    pairs.append(
                        {
                            "task": task,
                            "group": group,
                            "baseline": baseline,
                            "candidate": name,
                            "both_success": len(shared),
                            "n": len(results),
                            "candidate_minus_baseline": diff,
                        }
                    )
    return {"count": len(rows), "by_controller": table, "pairs": pairs}


def _hashes(output: Path) -> dict[str, str]:
    """读取结果目录 output 的核心文件，分块计算摘要。"""
    values = {}
    for name in RECORDS:
        hasher = sha256()
        with (output / name).open("rb") as src:
            for block in iter(lambda: src.read(65536), b""):
                hasher.update(block)
        values[name] = hasher.hexdigest()
    return values


def evaluate(
    output: Path,
    tasks: Sequence[str] = TASKS,
    *,
    formal: bool = False,
    folder: Path = WEIGHTS,
) -> dict:
    """向新目录 output 写入指定任务的开发或正式回合，返回汇总字典。"""
    manifest, factories = _setup(tasks, formal, folder)
    output.mkdir(parents=True, exist_ok=False)
    (output / "manifest.json").write_text(encode(manifest), encoding="utf-8")
    rows = []
    with (output / "episodes.jsonl").open("x", encoding="utf-8") as stream:
        for task, spec in manifest["tasks"].items():
            for case in spec["cases"]:
                for name, build in factories[task].items():
                    record = episode(Simulator(Scenario(**case)), build(), name)
                    stream.write(encode(record) + "\n")
                    stream.flush()
                    record.pop("trace")
                    rows.append(record)
    summary = _summary(rows)
    (output / "summary.json").write_text(encode(summary), encoding="utf-8")
    (output / "checksums.json").write_text(encode(_hashes(output)), encoding="utf-8")
    return summary


def verify(output: Path, folder: Path = WEIGHTS) -> dict:
    """校验 output 的全部配对和摘要，用 folder 内原策略逐拍重新执行。"""
    if json.loads((output / "checksums.json").read_bytes()) != _hashes(output):
        raise ValueError("输出不完整或摘要不符")
    manifest = json.loads((output / "manifest.json").read_bytes())
    expected, factories = _setup(
        tuple(manifest["tasks"]), manifest["split"] == "test", folder
    )
    if encode(manifest) != encode(expected):
        raise ValueError("实验登记或权重变化")
    cases = {
        (task, c["seed"], name): c
        for task, spec in manifest["tasks"].items()
        for c in spec["cases"]
        for name in factories[task]
    }
    rows = []
    with (output / "episodes.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            record = json.loads(line)
            task, name = record["task"], record["controller_id"]
            case = cases.pop((task, record["seed"], name), None)
            if case is None:
                raise ValueError("重复或未登记的回合")
            check = episode(Simulator(Scenario(**case)), factories[task][name](), name)
            # 墙钟耗时随机器波动。复算时使用原测量值，其他状态与动作逐项比对。
            for step, observed in zip(check["trace"], record["trace"], strict=True):
                ns = observed["inference_ns"]
                if type(ns) is not int or ns < 0:
                    raise ValueError("推理时长无效")
                step["inference_ns"] = ns
            check["metrics"] = measure(
                task, check["trace"], manifest["tasks"][task]["dt"]
            )
            if encode(check) != encode(record):
                raise ValueError(f"{task}/{name} 回合与复算不符")
            record.pop("trace")
            rows.append(record)
    if cases:
        raise ValueError("缺少评测回合")
    summary = _summary(rows)
    if encode(summary) != encode(json.loads((output / "summary.json").read_bytes())):
        raise ValueError("汇总与逐回合数据不同")
    return summary
