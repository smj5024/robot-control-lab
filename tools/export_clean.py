"""将已冻结的无噪声复验摘要转换为离线教学页数据，不导出任务或逐拍记录。"""

from __future__ import annotations

import argparse
import gzip
import json
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path

from harness.clean_cases import plan
from harness.clean_score import paired
from harness.clean_study import FREEZE, encode, inputs, locked


def render(folder: Path) -> str:
    """检查目录 folder 的清单、轨迹和配置，从配对指标生成 JavaScript 字符串。"""
    cfg, _, files = inputs()
    winner = locked(FREEZE, files)
    cases = plan("validation")
    hashes = json.loads((folder / "checksums.json").read_bytes())
    for name in (
        "manifest.json",
        "summary.json",
        "pid.jsonl.gz",
        "lqr.jsonl.gz",
        "mpc.jsonl.gz",
    ):
        if sha256((folder / name).read_bytes()).hexdigest() != hashes[name]:
            raise ValueError(f"复验文件校验失败：{name}")
    manifest = json.loads((folder / "manifest.json").read_bytes())
    if (
        manifest["split"] != "validation"
        or manifest["files"] != files
        or encode(manifest["cases"]) != encode([asdict(c) for c in cases])
    ):
        raise ValueError("仅允许导出对应版本的完整复验组")
    records = {}
    for key in ("pid", "lqr", "mpc"):
        with gzip.open(folder / (key + ".jsonl.gz"), "rt", encoding="utf8") as stream:
            rows = [json.loads(line)["row"] for line in stream]
        for row, case in zip(rows, cases, strict=True):
            if (row["key"], row["group"], row["block"]) != (
                case.key,
                case.group,
                case.block,
            ):
                raise ValueError("回合清单与配对工况不符")
        records[key] = rows
    groups = paired(records, cfg["bootstrap"])
    summary = json.loads((folder / "summary.json").read_bytes())
    if summary != dict(selected=winner, split="validation", groups=groups):
        raise ValueError("摘要与逐回合统计不一致")
    data = dict(protocol=cfg["id"], mpc=winner["params"], groups=groups)
    result = json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)
    return (
        "// 由 tools.export_clean 从无噪声配对复验生成。\nwindow.CleanResults = "
        + result
        + ";\n"
    )


def main() -> None:
    """无入参。解析复验路径和新输出路径，校验后写入网页数据，无返回值。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    body = render(args.folder)
    with args.out.open("x", encoding="utf8", newline="\n") as stream:
        stream.write(body)


if __name__ == "__main__":
    main()
