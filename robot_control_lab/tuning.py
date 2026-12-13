"""把中文调参指令变成有范围的开发集实验，保留所有尝试和原配置。"""

from __future__ import annotations

import argparse
import json
import math
import re
import unicodedata
from collections.abc import Callable
from dataclasses import asdict, dataclass
from pathlib import Path
from statistics import fmean
from tempfile import NamedTemporaryFile
from typing import Any

from .cases import Scenario, build_cases
from .core import Controller, Vector
from .inference import digest
from .models import defaults, make_controller
from .simulation import Simulator

Params = dict[str, float]
Report = dict[str, Any]

# 每个意图只对应开发集的一个选优方向。显式参数指令另行检查。
_GOALS = {
    "smooth": ("平稳", "平滑", "柔和", "减少抖动", "不要突然加速"),
    "track": ("跟紧", "跟得紧", "误差小", "提高精度", "减小误差"),
    "speed": ("快一点", "快一些", "更快", "快速回中", "缩短调节时间"),
    "overshoot": ("减少超调", "降低超调", "减小超调", "不要超调"),
    "effort": ("降低用力", "减少用力", "省力", "降低开销"),
    "disturbance": ("抗扰", "扰动恢复"),
}
_HYPOTHESES = {
    "smooth": "减弱反馈或加长前视距离，检验加速度变化和转向是否更平顺。",
    "track": "增强反馈或缩短前视距离，检验平均跟踪误差能否下降。",
    "speed": "增强反馈或缩短前视距离，检验稳定跟踪所需时间能否缩短。",
    "overshoot": "减弱比例反馈或增加阻尼，检验峰值超调能否减小。",
    "effort": "减弱反馈或增加动作惩罚，检验实际控制量平方积分能否减小。",
    "disturbance": "增强反馈或缩短前视距离，检验外扰组跟踪误差能否下降。",
    "explicit": "仅检验指定参数变更能否满足原有误差与稳定性要求。",
}
_ALIASES = {
    "角度权重q": "q_angle",
    "杆角权重q": "q_angle",
    "角度权重": "q_angle",
    "杆角权重": "q_angle",
    "q": "q_angle",
    "位置权重": "q_position",
    "转速权重": "q_speed",
    "前视距离": "lookahead",
    "航向增益": "k_heading",
    "位置增益": "k_position",
}
_COMMAND = re.compile(
    r"(?:请)?(?:把|将)?(?:(lqr|pid|lqi|pi|pose|pursuit)的?)?"
    r"([a-z_\u4e00-\u9fff]+?)"
    r"(调大|调小|增大|增加|提高|减小|降低|设为|设置为|改成|调到|=|翻倍|减半)"
    r"([一二三四两]|\d+(?:\.\d+)?)?(倍|%)?"
)


@dataclass(frozen=True)
class Intent:
    """参数和属性 goal (str) 为调参目标，parameter (str) 为显式调节项。

    value (float) 是倍数或目标值，relative (bool) 选择乘法或赋值。
    """

    goal: str
    parameter: str = ""
    value: float = 1.0
    relative: bool = True


def parse_request(text: str, task: str, method: str) -> Intent:
    """按任务 task、算法 method (str) 解析中文 text (str)，返回一个 Intent。"""
    values = defaults(task, method)
    normalized = unicodedata.normalize("NFKC", text).lower()
    text = re.sub(r"\s+", "", normalized).rstrip("。!")
    match = _COMMAND.fullmatch(text)
    if not match:
        goals = [key for key, words in _GOALS.items() if any(w in text for w in words)]
        if len(goals) != 1 or re.search(r"[0-9=]", text):
            raise ValueError("请只指定一个目标或一条明确的参数指令")
        return Intent(goals[0])

    algorithm, label, op, number, unit = match.groups()
    if algorithm and method != algorithm:
        raise ValueError("指令与所选控制器不一致")
    if label in ("r", "用力权重", "用力权重r"):
        label = "r_force" if "r_force" in values else "r_control"
    parameter = _ALIASES.get(label, label)
    if parameter not in values:
        raise ValueError(f"控制器 {method} 的可调项为 {list(values)}")
    if op in ("翻倍", "减半") and not number and not unit:
        return Intent("explicit", parameter, 2.0 if op == "翻倍" else 0.5)
    if not number:
        raise ValueError("请写出参数值或变化幅度")
    chinese = {"一": "1", "两": "2", "二": "2", "三": "3", "四": "4"}
    amount = float(chinese.get(number, number))
    if op in ("设为", "设置为", "调到", "改成", "=") and unit != "%":
        return Intent("explicit", parameter, amount, unit == "倍")
    if op in ("调大", "增大", "增加", "提高", "调小", "减小", "降低") and unit:
        sign = 1 if op in ("调大", "增大", "增加", "提高") else -1
        factor = 1 + sign * amount / (100 if unit == "%" else 1)
        return Intent("explicit", parameter, factor)
    raise ValueError("增减请使用百分比或倍数，绝对值请用‘设为’")


def _validate(params: Params, nominal: Params) -> None:
    """核对参数字典 params 和默认字典 nominal，超出允许范围时抛出 ValueError。"""
    if params.keys() != nominal.keys():
        raise ValueError("只能调整模型公开的控制参数")
    for key, value in params.items():
        low, high = nominal[key] / 4, nominal[key] * 4
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{key} 允许范围为 [{low:g}, {high:g}]")


def _candidates(intent: Intent, params: Params, index: int) -> list[Params]:
    """根据 intent、当前参数字典 params 和轮次 index (int) 生成最多三份候选。"""
    if intent.goal == "explicit":
        name = intent.parameter
        if name not in params or type(intent.value) not in (int, float):
            raise ValueError("显式调参必须使用已有参数和数值")
        value = intent.value * params[name] if intent.relative else intent.value
        if not math.isfinite(value):
            raise ValueError("参数值必须有限")
        return [{**params, name: value}]

    # 误差优先时尝试增大反馈。平稳优先时降低反馈或加长前视距离。
    # 权重 R 和前视距离的调整方向通常与比例增益相反。
    reducing = intent.goal in ("smooth", "effort", "overshoot")
    step = (0.15, 0.08, 0.04)[index]
    keys = [k for k in params if k != "tilt_limit_rad"]
    start = index * 3 % len(keys)
    keys = (keys[start:] + keys[:start])[:3]
    choices = []
    for key in keys:
        reverse = key.startswith("r_") or key == "lookahead"
        damping = key.endswith("kd") and intent.goal == "overshoot"
        delta = step if reverse == reducing or damping else -step
        choices.append({**params, key: params[key] * (1 + delta)})
    return choices


def _overshoot(task: str, initial: Vector, target: Vector, current: Vector) -> float:
    """从初态、目标、当前状态三个元组计算任务 task (str) 的正向超调量。"""
    if task == "rover":
        dx, dy = current[0] - target[0], current[1] - target[1]
        return max(0.0, dx * math.cos(target[2]) + dy * math.sin(target[2]))
    if task == "cartpole":
        return max(0.0, -math.copysign(1, initial[2]) * current[2])
    dx = target[0] - initial[0]
    if task == "motor":
        return max(0.0, math.copysign(1, dx) * (current[0] - target[0]))
    dz = target[1] - initial[1]
    distance = math.hypot(dx, dz)
    if not distance:
        return math.hypot(current[0] - target[0], current[1] - target[1])
    beyond = dx * (current[0] - target[0]) + dz * (current[1] - target[1])
    return max(0.0, beyond / distance)


def _measure(case: Scenario, policy: Controller) -> Report:
    """在单个开发工况 case 上运行 policy，返回误差、动态指标和终止信息字典。"""
    if case.split != "dev":
        raise ValueError("调参仅能使用开发工况")
    sim = Simulator(case)
    obs, target = sim.reset()
    policy.reset()
    dt = sim.plant.dt
    n = sim.plant.steps
    speed_index = {"rover": 3, "cartpole": 1, "motor": 0, "rotor": 3}[case.task]
    previous = sim.state
    previous_accel = 0.0
    vertical_accel = 0.0
    squared_error = effort = jerk = turn = overshoot = 0.0
    while not sim.done:
        step = sim.step(policy.act(obs, target))
        obs, target = step.observation, step.target
        squared_error += step.error**2
        effort += sum(x * x for x in step.applied) * dt
        overshoot = max(
            overshoot, _overshoot(case.task, sim.plant.initial, target, step.state)
        )
        accel = (step.state[speed_index] - previous[speed_index]) / dt
        jerk += ((accel - previous_accel) / dt) ** 2
        previous_accel = accel
        if case.task == "rotor":
            vz_accel = (step.state[4] - previous[4]) / dt
            jerk += ((vz_accel - vertical_accel) / dt) ** 2
            vertical_accel = vz_accel
        if case.task != "motor":
            turn += ((step.state[-1] - previous[-1]) / dt) ** 2
        previous = step.state
    # 提前越界缺失的每拍计入至少十倍容差，避免缩短轨迹换取较低误差。
    squared_error += (n - sim.index) * max(step.error, 10 * sim.task.tolerance) ** 2
    return {
        "seed": case.seed,
        "group": case.group,
        "ok": step.success,
        "failed": step.terminated,
        "error_sq": squared_error / n,
        "jerk_sq": jerk / sim.index,
        "turn_sq": turn / sim.index,
        "overshoot": overshoot,
        "effort": effort,
        "settle": (n - sim.dwell if step.success else n) * dt,
        "disturbed": bool(case.pulse),
    }


def _evaluate(cases: tuple[Scenario, ...], method: str, params: Params) -> Report:
    """用 method (str)、params (参数字典) 运行开发集 cases 元组，返回指标字典。"""
    policy = make_controller(cases[0].task, method, params)
    rows = [_measure(case, policy) for case in cases]
    by_group = {
        group: math.sqrt(fmean(r["error_sq"] for r in rows if r["group"] == group))
        for group in sorted({case.group for case in cases})
    }
    return {
        "rmse_by_group": by_group,
        "success": sum(r["ok"] for r in rows),
        "out_of_bounds": [r["seed"] for r in rows if r["failed"]],
        "timeout": [r["seed"] for r in rows if not r["ok"] and not r["failed"]],
        "rmse": math.sqrt(fmean(r["error_sq"] for r in rows)),
        "jerk_rms": math.sqrt(fmean(r["jerk_sq"] for r in rows)),
        "turn_rms": math.sqrt(fmean(r["turn_sq"] for r in rows)),
        "effort": fmean(r["effort"] for r in rows),
        "overshoot": fmean(r["overshoot"] for r in rows),
        "settle_s": fmean(r["settle"] for r in rows),
        "pulse_rmse": math.sqrt(fmean(r["error_sq"] for r in rows if r["disturbed"])),
    }


def _score(goal: str, result: Report, baseline: Report) -> float:
    """按 goal (str) 对结果和基线两个指标字典评分，返回越小越好的 float。"""
    if goal == "smooth":
        ratios = [
            result[key] / max(baseline[key], 1e-12)
            for key in ("jerk_rms", "turn_rms")
            if baseline[key] or result[key]
        ]
        return fmean(ratios) if ratios else 0.0
    metric = {
        "track": "rmse",
        "speed": "settle_s",
        "overshoot": "overshoot",
        "effort": "effort",
        "disturbance": "pulse_rmse",
        "explicit": "rmse",
    }[goal]
    return float(result[metric])


def _reject(goal: str, baseline: Report, current: Report, trial: Report) -> str:
    """对照原始、当前及试验结果字典，沿 goal (str) 给出拒绝理由，空串表示可选。"""
    if trial["success"] < baseline["success"]:
        return "完成数下降"
    if len(trial["out_of_bounds"]) > len(baseline["out_of_bounds"]):
        return "越界次数增加"
    if trial["rmse"] > 1.05 * baseline["rmse"]:
        return "跟踪误差相对原配置增加超过 5%"
    if goal == "explicit":
        return ""
    if goal == "smooth" and any(
        trial[k] > baseline[k] for k in ("jerk_rms", "turn_rms")
    ):
        return "加速度变化率或转向角加速度上升"
    if _score(goal, trial, baseline) >= _score(goal, current, baseline):
        return "目标指标没有改善"
    return ""


def _save(path: Path, record: Report) -> None:
    """在 path (Path) 原子保存 record (字典) 与内容摘要，返回 None。"""
    payload = {**record, "sha256": digest(record)}
    text = json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    with NamedTemporaryFile(
        "w", encoding="utf-8", dir=path.parent, delete=False
    ) as tmp:
        temporary = Path(tmp.name)
        tmp.write(text)
    try:
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def _read(path: Path) -> Report:
    """校验 path (Path) 内实验版本、完整性和完成标记，返回记录字典。"""
    record = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(record, dict) or record.pop("sha256", None) != digest(record):
        raise ValueError("调参文件校验失败")
    if record.get("version") != "tune-v1" or record.get("status") != "complete":
        raise ValueError("版本不匹配或调参尚未结束")
    return record


def load_controller(path: Path, *, original: bool = False) -> Controller:
    """从 path (Path) 读取选定参数。original (bool) 为真时返回原版控制器。"""
    data = _read(path)
    task, method = data["task"], data["method"]
    params = data["baseline" if original else "selected"]["params"]
    _validate(params, defaults(task, method))
    return make_controller(task, method, params)


def tune(
    task: str,
    method: str,
    request: str,
    output: Path,
    *,
    rounds: int = 3,
    params: Params | None = None,
    parser: Callable[[str, str, str], Intent] = parse_request,
) -> Report:
    """将 task、method 和 request (str) 交给 parser (可替换意图解析器)。

    params 是可选初始参数字典，rounds (int) 限制搜索轮数。每次尝试写入
    output (Path，新 JSON 文件)，返回基线、候选和选定参数组成的字典。
    """
    if type(rounds) is not int or not 1 <= rounds <= 3:
        raise ValueError("开发集调参最多三轮")
    nominal = defaults(task, method)
    original = {**nominal, **(params or {})}
    _validate(original, nominal)
    intent = parser(request, task, method)
    if not isinstance(intent, Intent) or intent.goal not in {*_GOALS, "explicit"}:
        raise ValueError("不支持的调参意图")
    # 解析器只能提出意图，不能选择测试集、修改指标、设置预算或提交代码。
    if type(intent.value) not in (int, float) or not math.isfinite(intent.value):
        raise ValueError("参数值必须是有限实数")
    if type(intent.relative) is not bool or not isinstance(intent.parameter, str):
        raise ValueError("调参格式错误")
    if intent.goal == "explicit" and intent.parameter not in nominal:
        raise ValueError("只能调整模型公开的控制参数")
    if intent.goal != "explicit" and intent.parameter:
        raise ValueError("一次只接受一个目标或一个显式参数")
    cases = build_cases(task, "dev")
    if not cases or any(case.split != "dev" or case.task != task for case in cases):
        raise ValueError("需要所选任务的独立开发集")
    baseline = _evaluate(cases, method, original)
    initial = {"params": original, "metrics": baseline}
    group_errors = baseline["rmse_by_group"]
    record: Report = {
        "version": "tune-v1",
        "status": "running",
        "task": task,
        "method": method,
        "request": request,
        "intent": asdict(intent),
        "split": "dev",
        "hypothesis": _HYPOTHESES[intent.goal],
        "highest_rmse_group": max(group_errors, key=group_errors.__getitem__),
        "criteria": {
            "rmse_limit": 1.05,
            "require_success": baseline["success"],
            "max_failures": len(baseline["out_of_bounds"]),
        },
        "cases_sha256": digest({"cases": [asdict(case) for case in cases]}),
        "seeds": [case.seed for case in cases],
        "budget": {"rounds": rounds, "per_round": 3},
        "baseline": initial,
        "selected": initial,
        "attempts": [],
    }
    # 每次使用新文件，防止两个进程误写同一份调参记录。
    output.parent.mkdir(parents=True, exist_ok=True)
    output.touch(exist_ok=False)
    _save(output, record)
    for index in range(rounds):
        current = record["selected"]
        best = current
        for values in _candidates(intent, current["params"], index):
            changes = {
                key: [current["params"][key], value]
                for key, value in values.items()
                if value != current["params"][key]
            }
            item: Report = {"round": index + 1, "params": values, "changes": changes}
            try:
                _validate(values, nominal)
                metrics = _evaluate(cases, method, values)
                item["metrics"] = metrics
                reason = _reject(intent.goal, baseline, best["metrics"], metrics)
                if reason:
                    item["reason"] = reason
                else:
                    if best is not current:
                        best["reason"] = "同轮有更好的候选"
                    best = item
            except (ValueError, ArithmeticError, RuntimeError) as exc:
                item["failure"] = str(exc)
            record["attempts"].append(item)
            _save(output, record)
        if best is not current:
            best["picked"] = True
            record["selected"] = {k: best[k] for k in ("params", "metrics")}
        _save(output, record)
        if intent.goal == "explicit":
            break
    record["status"] = "complete"
    _save(output, record)
    return record


def main() -> None:
    """执行命令行调参或恢复，打印所选参数，返回 None。"""
    cli = argparse.ArgumentParser(description="用开发集检验控制参数")
    cli.add_argument("--task", default="rover")
    cli.add_argument("--method", default="pose")
    cli.add_argument("--rounds", type=int, default=3)
    cli.add_argument("--out", type=Path, required=True)
    action = cli.add_mutually_exclusive_group(required=True)
    action.add_argument("--request", help="单个中文目标或参数修改")
    action.add_argument("--restore", type=Path, help="从指定记录恢复初始参数")
    args = cli.parse_args()
    if args.restore is not None:
        record = _read(args.restore)
        record["selected"] = record["baseline"]
        record["restored"] = True
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.touch(exist_ok=False)
        _save(args.out, record)
    else:
        record = tune(
            args.task, args.method, args.request, args.out, rounds=args.rounds
        )
    summary = {
        "baseline": record["baseline"]["metrics"],
        "selected": record["selected"],
        "rejections": [
            row.get("reason", row.get("failure"))
            for row in record["attempts"]
            if "reason" in row or "failure" in row
        ],
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
