"""绘制预登记的正式对照结果和独立开发集选模过程。

用法为 python plot_results.py RUN_DIRECTORY WEIGHTS_DIRECTORY --out results.png。
需安装 Matplotlib 和中文字体，也可用 --font 指定 TTF 或 TTC 文件。
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

SCENARIOS = {
    "small-tilt": "小初始倾角",
    "large-tilt": "大初始倾角",
    "noisy-upright": "带噪声直立",
    "impulse-disturbance": "水平力脉冲",
}
BASELINES = (("pid", "PID"), ("lqr", "LQR"))
METHOD_COLORS = ("#126e9a", "#a44c18", "#25714d")
CELL_COLORS = (
    "#edf3f6",
    "#d7e8ed",
    "#bedce3",
    "#94c5d2",
    "#68a4b8",
    "#2d7b95",
    "#16546c",
)


def read_json(path: Path) -> dict:
    """读取 path (Path) 中的 UTF-8 JSON，返回字典。"""
    return json.loads(path.read_text(encoding="utf-8"))


def configure_font(font: Path | None) -> None:
    """根据 font (Path 或 None) 选用给定字体或已安装的中文字体，返回 None。"""
    if font:
        font_manager.fontManager.addfont(font)
        name = font_manager.FontProperties(fname=font).get_name()
    else:
        for name in (
            "Microsoft YaHei",
            "Noto Sans CJK SC",
            "Source Han Sans SC",
            "SimHei",
        ):
            try:
                font_manager.findfont(name, fallback_to_default=False)
            except ValueError:
                continue
            break
        else:
            raise ValueError("Please provide a CJK TTF/TTC font with --font.")
    plt.rcParams.update(
        {
            "font.family": name,
            "font.size": 10,
            "axes.unicode_minus": False,
            "text.color": "#203344",
            "axes.labelcolor": "#203344",
            "xtick.color": "#405661",
            "ytick.color": "#405661",
            "savefig.facecolor": "white",
        }
    )


def load_inputs(run: Path, weights: Path) -> tuple[list, list, list]:
    """读取 run 和 weights (Path，实验和模型目录)，返回标签、成绩矩阵和曲线列表元组。"""
    manifest = read_json(run / "manifest.json")
    digests = read_json(run / "checksums.json")
    for file in ("manifest.json", "episodes.jsonl", "summary.json"):
        if hashlib.sha256((run / file).read_bytes()).hexdigest() != digests[file]:
            raise ValueError(f"Run digest mismatch: {file}")
    summary = read_json(run / "summary.json")
    by_id = {c["id"]: c for c in manifest["controllers"]}
    rl = sorted(
        (c for c in by_id.values() if c["family"] == "rl"),
        key=lambda c: c["training_seed"],
    )
    if [c["training_seed"] for c in rl] != [11, 22, 33]:
        raise ValueError("Expected the three registered PPO seeds 11, 22 and 33.")
    ids = [x[0] for x in BASELINES] + [c["id"] for c in rl]
    totals = {(r["scenario"], r["controller_id"]): r for r in summary["by_controller"]}
    matrix = []
    for scenario in SCENARIOS:
        cells = [totals[(scenario, c)] for c in ids]
        if any(c["episodes"] != 6 for c in cells):
            raise ValueError(f"Unexpected formal case count for {scenario}")
        matrix.append([c["status_counts"]["success"] for c in cells])
    curves = []
    for c in rl:
        meta = manifest["protocol"]["controllers"]["rl"][c["id"]]
        file = weights / meta["weight_file"]
        raw = file.read_bytes()
        if hashlib.sha256(raw).hexdigest() != meta["file_sha256"]:
            raise ValueError(f"Checkpoint digest mismatch: {file}")
        snap = json.loads(raw)
        train = snap["training"]
        history = train["history"]
        updates = [r["update"] for r in history]
        values = [r["dev_successes"] for r in history]
        selected = train["selected_update"]
        if (
            snap["training_seed"] != c["training_seed"]
            or selected not in updates
            or any(row["dev_episodes"] != 16 for row in history)
        ):
            raise ValueError("Checkpoint and validation set disagree with the study.")
        curves.append((c["training_seed"], updates, values, selected))
    labels = [x[1] for x in BASELINES] + [f"PPO\n种子 {c['training_seed']}" for c in rl]
    return labels, matrix, curves


def graph(run: Path, weights: Path, output: Path, font: Path | None) -> None:
    """读取 run 与 weights (Path)，按 font (可选字体路径) 绘图。
    保存到 output (Path)，返回 None。
    """
    configure_font(font)
    labels, matrix, curves = load_inputs(run, weights)
    fig = plt.figure(figsize=(13.8, 7.8), facecolor="white")
    fig.subplots_adjust(0, 0, 1, 1)
    fig.text(0.055, 0.939, "倒立摆直立平衡实验", size=25, weight="bold", va="top")
    fig.text(0.055, 0.860, "正式工况表现与独立开发集选模", size=13, color="#45606a")
    fig.add_artist(
        Line2D(
            [0.055, 0.949],
            [0.820, 0.820],
            transform=fig.transFigure,
            color="#c3d1d7",
            lw=1,
        )
    )

    fig.text(0.055, 0.759, "A    正式评测成功数", size=16, weight="bold")
    fig.text(0.055, 0.716, "每格 6 个回合，同一行使用相同的工况和评测种子。", size=10)
    fig.text(0.564, 0.759, "B    PPO 训练期间的开发集表现", size=16, weight="bold")
    fig.text(0.564, 0.716, "每 10 轮更新评测一次。每个点的分母为 16。", size=10)

    heat = fig.add_axes([0.151, 0.263, 0.349, 0.340])
    palette = ListedColormap(CELL_COLORS)
    norm = BoundaryNorm([k - 0.5 for k in range(8)], palette.N)
    heat.imshow(matrix, cmap=palette, norm=norm, interpolation="nearest", aspect="auto")
    heat.set_xticks(range(len(labels)), labels)
    heat.set_yticks(range(len(SCENARIOS)), SCENARIOS.values())
    heat.tick_params(length=0, pad=10, labelsize=11)
    heat.xaxis.tick_top()
    for spine in heat.spines.values():
        spine.set_visible(False)
    for row, scores in enumerate(matrix):
        for col, score in enumerate(scores):
            heat.add_patch(
                Rectangle((col - 0.5, row - 0.5), 1, 1, fc="none", ec="white", lw=2)
            )
            heat.text(
                col,
                row,
                str(score),
                ha="center",
                va="center",
                size=19,
                weight="bold",
                color="white" if score >= 5 else "#183745",
            )

    fig.text(0.151, 0.198, "成功数", size=9.5, va="center")
    legend = fig.add_axes([0.209, 0.190, 0.196, 0.020])
    legend.imshow(
        [list(range(7))],
        aspect="auto",
        cmap=palette,
        norm=norm,
        interpolation="nearest",
    )
    legend.set_xticks([0, 6], ["0", "6"])
    legend.tick_params(axis="x", length=0, pad=2, labelsize=8)
    legend.set_yticks([])
    for spine in legend.spines.values():
        spine.set_visible(False)

    for i, (seed, updates, values, selected) in enumerate(curves):
        ax = fig.add_axes([0.627, 0.534 - i * 0.155, 0.302, 0.113])
        color = METHOD_COLORS[i]
        ax.set_xlim(5, 125)
        ax.set_ylim(-1.25, 17.3)
        ax.set_axisbelow(True)
        ax.grid(axis="y", lw=0.65, color="#dce5e8")
        ax.plot(
            updates,
            values,
            lw=1.7,
            marker="o",
            ms=4.4,
            color=color,
            markeredgewidth=0.65,
            markeredgecolor="white",
        )
        pick = values[updates.index(selected)]
        ax.scatter(
            selected, pick, marker="*", s=137, zorder=4, fc=color, ec="#17313c", lw=0.9
        )
        ax.set_yticks([0, 8, 16], ["0", "8", "16"])
        ax.set_xticks([10, 30, 50, 70, 90, 110, 120])
        ax.tick_params(axis="both", length=0, pad=3, labelsize=8.5)
        ax.tick_params(axis="x", labelbottom=i == len(curves) - 1)
        for side in ("left", "top", "right"):
            ax.spines[side].set_visible(False)
        ax.spines["bottom"].set_color("#adbcc3")
        if i == len(curves) - 1:
            ax.set_xlabel("PPO 更新轮次", size=9.2, labelpad=3)
        ax.text(
            -0.212,
            0.7,
            f"种子 {seed}",
            transform=ax.transAxes,
            color=color,
            size=11.2,
            weight="bold",
        )
        ax.text(
            -0.212,
            0.30,
            f"选中 {selected} 轮",
            transform=ax.transAxes,
            color="#526974",
            size=8.7,
        )

    fig.add_artist(
        Line2D(
            [0.055, 0.949],
            [0.122, 0.122],
            transform=fig.transFigure,
            color="#c3d1d7",
            lw=1,
        )
    )
    fig.text(
        0.055,
        0.079,
        "星形标记为冻结的训练轮次。选模先比较开发集成功数，并列时取平均回报较高者。",
        size=10.2,
    )
    fig.text(
        0.055,
        0.041,
        "正式评测仅在选模完成后运行。"
        "四类工况共 24 个配对条件，五个控制器快照共 120 回合。",
        size=9.4,
        color="#526974",
    )
    fig.savefig(output, dpi=165, metadata={"Title": "倒立摆直立平衡实验"})
    plt.close(fig)


def main() -> None:
    """从命令行读取目录、文件和字体选项，绘制结果图并返回 None。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("weights", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--font", type=Path)
    args = parser.parse_args()
    graph(args.run, args.weights, args.out, args.font)


if __name__ == "__main__":
    main()
