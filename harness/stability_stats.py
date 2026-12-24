"""按相同观察时长和共同入带时刻比较，预警只使用每拍决策时可获得的信号。"""

from __future__ import annotations

from collections import Counter, defaultdict
from math import sqrt
from statistics import fmean

import numpy as np
from scipy.stats import rankdata

from .benchmarks.cartpole import STABLE_LIMITS
from .estimation_score import HOLD
from .stability_trials import END, MASKS, METHODS, WINDOW

LIMIT = STABLE_LIMITS[1]


def window(trace: list[dict]) -> dict:
    """给定恢复后逐拍列表 trace，返回各轴越线、连续保持及推力代价。"""
    if not trace or len(trace) > WINDOW:
        raise ValueError("恢复观察窗长度错误")
    first = next((i for i, s in enumerate(trace) if not s["stable"]), len(trace))
    result: dict[str, float] = {f"hold{n}": int(first >= n) for n in (8, 15, 45)}
    for i, key in enumerate(("position", "speed", "angle", "rate")):
        result[key] = int(any(s["outside"][i] for s in trace))
    result["ticks"] = first
    result["force"] = sqrt(fmean(s["applied"] ** 2 for s in trace))
    result["delta"] = sqrt(fmean(s["delta"] ** 2 for s in trace))
    return result


def alarms(trace: list[dict], horizon: int) -> list[dict]:
    """由原噪声观察窗 trace 和提前拍数 horizon 返回首次失稳前的预测与离线标签。"""
    rows = []
    for i in range(len(trace) - horizon + 1):
        step = trace[i]
        rows.append(
            dict(
                scores=step["scores"],
                path=step["path"],
                feasible=step["minimum"] is not None and step["minimum"] <= LIMIT,
                event=any(s["outside"][1] for s in trace[i : i + horizon]),
            )
        )
        if not step["stable"]:
            break
    return rows


def auc(values: list[float], events: list[bool]) -> float | None:
    """以同长分数 values 和布尔标签 events 返回含并列半分的 ROC 面积，单类留空。"""
    pos = sum(events)
    neg = len(events) - pos
    if not pos or not neg:
        return None
    ranks = rankdata(values)
    return float((ranks[events].sum() - pos * (pos + 1) / 2) / (pos * neg))


def warning(rows: list[dict]) -> dict:
    """由同一方法和预测窗口的 rows 逐拍列表返回区分度、命中和约束路径。"""
    if not rows:
        return {"n": 0}
    events = [r["event"] for r in rows]
    scores = {
        k: [r["scores"][k] for r in rows]
        for k, v in rows[0]["scores"].items()
        if v is not None
    }
    hits = [r for r in rows if r["event"]]
    detected = [r for r in hits if r["scores"]["prediction"] > LIMIT]
    return dict(
        n=len(rows),
        events=len(hits),
        auc={k: auc(v, events) for k, v in scores.items()},
        paths=dict(Counter(r["path"] for r in hits)),
        alarms={
            k: dict(
                hit=sum(r["scores"][k] > LIMIT for r in hits),
                false=sum(r["scores"][k] > LIMIT and not r["event"] for r in rows),
            )
            for k in ("speed", "prediction", "risk")
        },
        predicted_feasible=sum(r["feasible"] for r in detected)
        if rows[0]["path"] != "guard"
        else None,
    )


def paired(
    left: list[dict | None], right: list[dict | None], indices: np.ndarray
) -> dict:
    """按左右同源列表 left、right 及镜像块下标矩阵 indices 返回配对差和 95% 区间。"""
    if len(left) != len(right) or len(left) != 2 * indices.shape[1]:
        raise ValueError("配对样本不完整")
    keep = [(a, b) for a, b in zip(left, right, strict=True) if a and b]
    if not keep:
        return {"n": 0}
    # 未恢复时保留块的位置，重采样后用该次共同观测数作分母。
    counts = np.asarray([int(bool(a and b)) for a, b in zip(left, right, strict=True)])
    denom = counts.reshape(-1, 2).sum(axis=1)[indices].sum(axis=1)
    result: dict = {"n": len(keep)}
    for key in keep[0][0]:
        x, y = (fmean(p[i][key] for p in keep) for i in (0, 1))
        rate = key not in ("delta", "force", "ticks")
        item: dict = dict(
            left=round(x * len(keep)) if rate else x,
            right=round(y * len(keep)) if rate else y,
            diff=x - y,
        )
        if key in (
            "hold8",
            "hold15",
            "hold45",
            "speed",
            "position",
            "success",
            "sustained",
            "recovered",
        ):
            diff = np.array(
                [
                    int(a[key]) - int(b[key]) if a and b else 0
                    for a, b in zip(left, right, strict=True)
                ]
            )
            total = diff.reshape(-1, 2).sum(axis=1)[indices].sum(axis=1)
            item["ci"] = np.quantile(
                total[denom > 0] / denom[denom > 0], [0.025, 0.975]
            ).tolist()
        result[key] = item
    return result


def original(row: dict) -> dict:
    """按原回合 row 的前 90 拍返回终点成功、首次恢复与持续标志，失败记零。"""
    t = row["trace"][:END]
    first = row["starts"][0] if row["starts"] else None
    success = (
        len(t) == END and not t[-1]["failed"] and all(s["stable"] for s in t[-HOLD:])
    )
    return dict(
        success=int(success),
        recovered=int(first is not None),
        sustained=int(
            success and first is not None and all(s["stable"] for s in t[first:])
        ),
    )


class Summary:
    """按工况流式汇总。pairs 留下成对摘要，risks 仅收集原噪声预警样本。"""

    def __init__(self) -> None:
        """无入参。初始化同种子配对和当拍预警记录。"""
        self.pairs: dict[str, list[tuple[dict | None, dict | None]]] = defaultdict(list)
        self.risks: dict[str, list[dict]] = defaultdict(list)

    def match(self, key: str, a: dict, b: dict) -> None:
        """按比较名 key 记录两行 a、b 首次同拍连续达标后的固定窗。"""
        k = min(set(a["starts"]) & set(b["starts"]), default=None)
        self.pairs[key].append(
            (window(a["trace"][k : k + WINDOW]), window(b["trace"][k : k + WINDOW]))
            if k is not None
            else (None, None)
        )

    def add(self, batch: list[dict]) -> None:
        """从同源六个回合 batch 记录自然结果、反事实分叉和同拍比较。"""
        pulse = {
            r["controller_id"]: r for r in batch if r["case_id"].startswith("pulse-")
        }
        quiet = {
            r["controller_id"]: r for r in batch if r["case_id"].startswith("noise15-")
        }
        metrics = {}
        recovered = {}
        for name in METHODS:
            r = pulse[name]
            self.match(f"{name}/quiet", r, quiet[name])
            full = None
            if r["starts"]:
                first = r["starts"][0]
                trace = r["trace"][first : first + WINDOW]
                full = window(trace)
                for h in (1, 4):
                    self.risks[f"{name}/{h}"].extend(alarms(trace, h))
            if name != "g13":
                for branch in MASKS:
                    other = window(r["forks"][branch]) if full else None
                    self.pairs[f"{name}/{branch}"].append((full, other))
            recovered[name] = full
            metrics[name] = original(r) | {
                f"hold{n}": full[f"hold{n}"] if full else 0 for n in (8, 15, 45)
            }
        for a, b in (("b12", "m33"), ("m33", "g13"), ("b12", "g13")):
            self.pairs[f"{a}/{b}/all"].append((metrics[a], metrics[b]))
            self.pairs[f"{a}/{b}/both"].append((recovered[a], recovered[b]))
            self.match(f"{a}/{b}/common", pulse[a], pulse[b])

    def report(self, cfg: dict) -> dict:
        """按登记字典 cfg 对完整镜像块重采样，返回配对摘要和逐拍描述性预警统计。"""
        n = cfg["dev"]["pairs"]
        rng = np.random.default_rng(cfg["dev"]["bootstrap"])
        indices = rng.integers(n, size=(cfg["resamples"], n))
        return dict(
            pairs={
                k: paired([a for a, _ in v], [b for _, b in v], indices)
                for k, v in self.pairs.items()
            },
            risks={k: warning(v) for k, v in self.risks.items()},
        )
