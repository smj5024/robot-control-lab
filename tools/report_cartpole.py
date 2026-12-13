"""从已完成评测的记录生成中文倒立摆对照报告。"""

import argparse
import hashlib
import json
from collections import Counter
from math import degrees
from pathlib import Path
from statistics import mean

STATUSES = ("success", "failure", "timeout")


def read_json(path):
    """读取 path (Path) 中的 JSON，返回解析结果。"""
    return json.loads(path.read_text(encoding="utf-8"))


def sha256(path):
    """计算 path (Path) 指向文件的 SHA-256，返回十六进制字符串。"""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def has_force(inputs):
    """传入 inputs (逐拍输入字典序列)，返回是否包含非零扰动力的 bool。"""
    return any(any(sample["disturbance"]) for sample in inputs)


def text_cell(value):
    """转义 value (任意类型) 的表格竖线与换行，返回可放入表格的 str。"""
    return str(value).replace("|", "&#124;").replace("\n", " ")


def table(headers, rows):
    """用 headers (表头序列) 和 rows (行序列) 生成 Markdown 表格字符串。"""

    def line(values):
        """把 values (单行字段序列) 拼为一行 Markdown 表格文本，返回 str。"""
        return "| " + " | ".join(map(text_cell, values)) + " |"

    return "\n".join([line(headers), line(["---"] * len(headers)), *map(line, rows)])


def value_str(value, *, signed=False):
    """输入 value (数值或 None) 和 signed (bool，是否标正负号)，返回格式化字符串。"""
    if value is None:
        return "—"
    return format(value, "+.4f" if signed else ".4f")


def load(run):
    """检查 run (实验目录 Path)，返回清单、工况、控制器、回合和摘要组成的元组。"""
    names = ("manifest.json", "episodes.jsonl", "summary.json")
    digests = {name: sha256(run / name) for name in names}
    if read_json(run / "checksums.json") != digests:
        raise ValueError("Input hashes differ from checksums.json; verify the run.")
    manifest = read_json(run / "manifest.json")
    summary = read_json(run / "summary.json")
    cases = {(c["scenario"], c["seed"]): c for c in manifest["cases"]}
    controllers = {c["id"]: c for c in manifest["controllers"]}
    if len(cases) != len(manifest["cases"]) or len(controllers) != len(
        manifest["controllers"]
    ):
        raise ValueError("Duplicate case or controller in manifest.")
    episodes = {}
    with (run / "episodes.jsonl").open(encoding="utf-8") as stream:
        for raw in stream:
            e = json.loads(raw)
            key = (e["scenario"], e["seed"], e["controller_id"])
            if key in episodes or e["status"] not in STATUSES:
                raise ValueError(f"Duplicate episode or invalid status: {key!r}")
            episodes[key] = e
    if set(episodes) != {(s, seed, c) for s, seed in cases for c in controllers}:
        raise ValueError("Episode coverage disagrees with manifest.")
    if len(summary["by_controller"]) != len({s for s, _ in cases}) * len(controllers):
        raise ValueError("Unexpected summary coverage.")
    for row in summary["by_controller"]:
        group = [
            e
            for (s, _, c), e in episodes.items()
            if s == row["scenario"] and c == row["controller_id"]
        ]
        counts = Counter(e["status"] for e in group)
        if len(group) != row["episodes"] or any(
            counts[k] != row["status_counts"][k] for k in STATUSES
        ):
            raise ValueError("Summary and raw outcomes disagree.")
    return manifest, cases, controllers, episodes, digests


def output_text(run):
    """读取 run (实验目录 Path)，返回包含总体与逐工况配对比较的 Markdown 字符串。"""
    manifest, cases, controllers, episodes, digests = load(run)
    scenarios = list(dict.fromkeys(s for s, _ in cases))
    groups = [
        ("全部", list(cases)),
        *((s, [k for k in cases if k[0] == s]) for s in scenarios),
    ]
    baselines = [k for k, v in controllers.items() if v["family"] == "traditional"]
    policies = [k for k, v in controllers.items() if v["family"] == "rl"]
    pairs = [(b, p) for b in baselines for p in policies]
    traditional_pair = manifest["protocol"].get("controller_pair")
    if traditional_pair:
        pairs.append((traditional_pair["baseline"], traditional_pair["candidate"]))

    def records(keys, controller):
        """用 keys (工况键序列)、controller (标识 str) 查找记录，返回回合字典列表。"""
        return [episodes[k[0], k[1], controller] for k in keys]

    def train_seed(controller):
        """根据 controller (标识 str) 返回训练种子字符串，传统方法显示横线。"""
        seed = controllers[controller]["training_seed"]
        return "—" if seed is None else str(seed)

    def paired_stats(keys, base, candidate):
        """按 keys (工况键序列) 配对 base 与 candidate (控制器标识 str)，
        返回各类成功数、共同成功样本上的差值及有效样本数组成的列表。
        """
        matched = list(zip(records(keys, base), records(keys, candidate), strict=True))
        flags = Counter(
            (a["status"] == "success", b["status"] == "success") for a, b in matched
        )
        joint = [(a, b) for a, b in matched if a["status"] == b["status"] == "success"]
        output = [
            len(matched),
            len(joint),
            flags[False, True],
            flags[True, False],
            flags[False, False],
        ]
        for metric, convert in [("tracking_error", degrees), ("control_effort", float)]:
            diffs = [
                convert(b["metrics"][metric] - a["metrics"][metric])
                for a, b in joint
                if b["metrics"][metric] is not None and a["metrics"][metric] is not None
            ]
            output.append(
                f"{value_str(mean(diffs), signed=True)} ({len(diffs)})"
                if diffs
                else "— (0)"
            )
        return output

    overall = {
        c: sum(e["status"] == "success" for e in records(list(cases), c))
        for c in controllers
    }
    header = manifest["protocol"]
    parts = [
        "# 倒立摆直立平衡评测结果",
        f"协议 `{header['id']}`，版本 `{header['revision']}`。"
        f"本次运行覆盖 {len(scenarios)} 类工况、{len(cases)} 个配对初态及外部输入序列，"
        f"{len(controllers)} 个控制器快照各完成一遍，共 {len(episodes)} 回合。",
    ]
    intro = "，".join(f"{c} 成功 {overall[c]}/{len(cases)}" for c in baselines)
    if policies:
        by_method = {}
        for c in policies:
            method = controllers[c].get("method") or c
            by_method.setdefault(method, []).append(c)
        for method, ids in by_method.items():
            details = "、".join(
                f"{train_seed(c)} 种子 {overall[c]}/{len(cases)}" for c in ids
            )
            intro += f"，{method} 的独立训练结果为{details}"
    parts += [
        "## 总览",
        f"{intro}。结果仅描述这批仿真工况与冻结策略。"
        "各训练种子使用同一批评测条件，传统基线在每个条件只运行一次。",
    ]

    if policies:
        parts.append(
            "下表按工况比较成功数。RL 一列给出各独立训练种子的最小值与最大值，"
            "同一行的分母均为该工况实际预登记的初态数。"
        )
        scope_rows = []
        for scenario, keys in groups[1:]:
            counts = {
                c: sum(e["status"] == "success" for e in records(keys, c))
                for c in controllers
            }
            for method, ids in by_method.items():
                lo = min(counts[c] for c in ids)
                hi = max(counts[c] for c in ids)
                span = str(lo) if lo == hi else f"{lo}–{hi}"
                scope_rows.append(
                    [
                        scenario,
                        len(keys),
                        *[counts[b] for b in baselines],
                        method,
                        len(ids),
                        span,
                    ]
                )
        parts.append(
            table(
                [
                    "工况",
                    "每种快照的分母",
                    *[f"{c} 成功数" for c in baselines],
                    "RL 方法",
                    "训练种子数",
                    "RL 成功数范围",
                ],
                scope_rows,
            )
        )

    outcome_rows = []
    for scenario, keys in groups:
        for c in controllers:
            group = records(keys, c)
            counts = Counter(e["status"] for e in group)
            outcome_rows.append(
                [
                    scenario,
                    c,
                    train_seed(c),
                    len(keys),
                    *[counts[k] for k in STATUSES],
                    f"{100 * counts['success'] / len(group):.1f}%",
                ]
            )
    parts += [
        "## 稳定性",
        "成功率的分母包括超时与失败。总体行按预登记的全部工况计算。",
        table(
            ["工况", "快照", "训练种子", "回合数", "成功", "失败", "超时", "成功率"],
            outcome_rows,
        ),
    ]

    if pairs:
        parts += [
            "## 同工况配对比较",
            "每行按同一工况和同一评测种子配对。差值取候选减基线，再在有效配对上求均值。"
            "角度指标是回合内的角度均方根误差（RMSE），推力开销是实际电机力的平方时间积分。"
            "两项指标仅比较双方都成功的回合，括号内为有效配对数。"
            "负值表示候选的误差或开销较小。",
        ]
        paired_rows = []
        for scenario, keys in groups:
            for base, candidate in pairs:
                stats = paired_stats(keys, base, candidate)
                paired_rows.append(
                    [scenario, candidate, train_seed(candidate), base, *stats]
                )
        parts.append(
            table(
                [
                    "工况",
                    "候选",
                    "训练种子",
                    "基线",
                    "配对数",
                    "都成功",
                    "仅候选成功",
                    "仅基线成功",
                    "都未成功",
                    "ΔRMSE ° (n)",
                    "Δ开销 N²·s (n)",
                ],
                paired_rows,
            )
        )

    pulse_keys = {k for k, case in cases.items() if has_force(case["inputs"])}
    parts += ["## 外力扰动与恢复"]
    if not pulse_keys:
        if any(e["metrics"]["recovery_time"] is not None for e in episodes.values()):
            raise ValueError("Recovery was reported in a run without force events.")
        parts.append("所有工况均无外力扰动，恢复时间不适用。")
    else:
        recovery_rows = []
        for scenario, keys in groups:
            if scenario == "全部":
                continue
            for c in controllers:
                group = records(keys, c)
                scheduled = [
                    e for k, e in zip(keys, group, strict=True) if k in pulse_keys
                ]
                exposed = [
                    e
                    for e in scheduled
                    if has_force(
                        t for t in e["trace"] if t.get("applied_action") is not None
                    )
                ]
                observed = [
                    e["metrics"]["recovery_time"]
                    for e in exposed
                    if e["metrics"]["recovery_time"] is not None
                ]
                if sum(e["metrics"]["recovery_time"] is not None for e in group) != len(
                    observed
                ):
                    raise ValueError("Recovery before exposure or in a no-pulse case.")
                recovery_rows.append(
                    [
                        scenario,
                        c,
                        len(keys),
                        len(keys) - len(scheduled),
                        len(scheduled) - len(exposed),
                        len(exposed),
                        len(observed),
                        len(exposed) - len(observed),
                        value_str(mean(observed) if observed else None),
                    ]
                )
        parts += [
            "发力前已结束的回合单列。“未恢复”只计实际受扰且截至真实终止时刻仍无确认恢复的回合。"
            "平均时间仅在有实测恢复的样本上计算。",
            table(
                [
                    "工况",
                    "快照",
                    "全部",
                    "无事件",
                    "施扰前结束",
                    "实际受扰",
                    "确认恢复",
                    "受扰未恢复",
                    "平均恢复 s",
                ],
                recovery_rows,
            ),
        ]

        paired_recoveries = []
        for scenario, keys in groups[1:]:
            scheduled = [k for k in keys if k in pulse_keys]
            if not scheduled:
                continue
            for base, candidate in pairs:
                diffs = []
                for k in scheduled:
                    a = episodes[k[0], k[1], base]["metrics"]["recovery_time"]
                    b = episodes[k[0], k[1], candidate]["metrics"]["recovery_time"]
                    if a is not None and b is not None:
                        diffs.append(b - a)
                paired_recoveries.append(
                    [
                        scenario,
                        candidate,
                        train_seed(candidate),
                        base,
                        len(scheduled),
                        len(diffs),
                        value_str(mean(diffs) if diffs else None, signed=True),
                    ]
                )
        if paired_recoveries:
            parts += [
                "恢复时间的配对差按同一场景与评测种子计算。双方均记录到恢复时间即纳入，"
                "覆盖情况见“双方确认恢复”列。",
                table(
                    [
                        "工况",
                        "候选",
                        "训练种子",
                        "基线",
                        "预设脉冲对数",
                        "双方确认恢复",
                        "平均恢复时间差 s",
                    ],
                    paired_recoveries,
                ),
            ]

    parts += [
        "## 数据与复核",
        "复核使用同一目录的三个原始文件，"
        "可在仓库根目录执行 `python -m harness verify <运行目录>` 校验哈希与配对批次。",
        table(["文件", "SHA-256"], [[k, f"`{v}`"] for k, v in digests.items()]),
    ]
    return "\n\n".join(parts) + "\n"


def main():
    """解析命令行的实验目录和报告路径，写入中文报告并返回 None。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Completed harness run directory")
    parser.add_argument("--out", type=Path, required=True, help="Output Markdown path")
    args = parser.parse_args()
    report = output_text(args.run)
    with args.out.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write(report)


if __name__ == "__main__":
    main()
