"""独立核对开发选优记录，按测量到达时刻拆分无外力末段、冲击和恢复。"""

from __future__ import annotations

import argparse
import json
from math import sqrt
from pathlib import Path
from statistics import fmean

from robot_control_lab import study

from . import estimation_study as old
from .phase_cases import plan, settings
from .phase_stats import summarize
from .phase_study import FREEZE, inputs, locked, selection
from .phase_trials import metrics
from .stability_trials import END, OFF, WINDOW, starts


def periods(trace: list[dict], group: str) -> dict:
    """按工况 group 从逐拍记录 trace 提取固定时段的估计误差和力差均方根。"""
    # 物理第 31 到 34 拍受力，测量到来时对应下标 31 到 34 的决策。
    ranges = (
        {"shock": (END // 3 + 1, OFF + 1), "return": (OFF + 1, OFF + 16)}
        if group == "pulse"
        else {"late": (END - 30, END)}
    )
    output = {}
    for label, (begin, end) in ranges.items():
        if len(trace) < end:
            continue
        part = trace[begin:end]
        errors = [
            sqrt(fmean((r["x"][j] - r["truth"][j]) ** 2 for r in part)) for j in (2, 3)
        ]
        output[label] = [*errors, sqrt(fmean(r["delta"] ** 2 for r in part))]
    return output


def common(left: list[dict], right: list[dict]) -> tuple[int, int] | None:
    """从左右两条物理轨迹取首次同拍恢复点，返回双方连续保持 45 拍的标记。"""
    first = min(set(starts(left)) & set(starts(right)), default=None)
    if first is None:
        return None

    def stayed(trace: list[dict]) -> int:
        """输入逐拍记录 trace，返回窗口完整且全程稳定时的 1，否则返回 0。"""
        assert first is not None
        part = trace[first : first + WINDOW]
        return int(len(part) == WINDOW and all(r["stable"] for r in part))

    return stayed(left), stayed(right)


def audit(folder: Path) -> dict:
    """从本地证据目录 folder 重算原始评分与选择，返回分阶段诊断字典。"""
    old._document(folder / "checksums.json", study._hashes(folder), True)
    manifest = json.loads((folder / "manifest.json").read_bytes())
    split = manifest["split"]
    files, params, _ = inputs()
    if split == "validation":
        params = locked(files, params)
    elif split != "dev":
        raise ValueError("仅接受完整的开发或复验批次")
    if manifest["methods"] != list(params) or manifest["parameters"] != params:
        raise ValueError("候选顺序或配置与定版不符")
    samples = plan(split)
    rows: dict[str, list[dict]] = {k: [] for k in params}
    windows: dict[str, list[list[float]]] = {}
    paired = []
    with (folder / "episodes.jsonl").open(encoding="utf8") as src:
        for sample in samples:
            traces = []
            for name in params:
                row = json.loads(src.readline())
                if (
                    row["controller_id"] != name
                    or row["case_id"] != sample.key
                    or row["group"] != sample.group
                    or row["block"] != sample.block
                ):
                    raise ValueError("轨迹与配对清单不一致")
                rows[name].append(metrics(row))
                if split == "validation":
                    traces.append(row["trace"])
                    for section, values in periods(row["trace"], sample.group).items():
                        windows.setdefault(
                            f"{name}/{sample.group}/{section}", []
                        ).append(values)
            if split == "validation" and sample.group == "pulse":
                pair = common(traces[0], traces[1])
                if pair is not None:
                    paired.append(pair)
        if src.read(1):
            raise ValueError("多余回合")
    groups = [s.group for s in samples]
    results = {
        k: summarize(v, rows["a12"], groups, settings()[split]) for k, v in rows.items()
    }
    report: dict = {"results": results}
    if split == "dev":
        frozen = selection(results, files, params)
        if study.encode(frozen) != study.encode(json.loads(FREEZE.read_bytes())):
            raise ValueError("选择记录与逐拍复算不符")
        report["selection"] = frozen
    old._document(folder / "summary.json", report, True)
    costs = {
        k: [len(v), *[fmean(column) for column in zip(*v, strict=True)]]
        for k, v in windows.items()
    }
    return dict(
        methods=list(params),
        size=len(samples),
        phases=costs,
        common=[len(paired), sum(a for a, _ in paired), sum(b for _, b in paired)],
    )


def main() -> None:
    """无入参。逐例核验指定目录，打印样本量、角度与角速度误差及推力差。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(study.encode(audit(parser.parse_args().folder)))


if __name__ == "__main__":
    main()
