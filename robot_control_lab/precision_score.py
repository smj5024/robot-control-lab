"""同组倒立摆成绩判定与共同成功样本的配对比较。"""

from __future__ import annotations

from statistics import fmean

from .study import SEEDS

LEARNED = tuple(f"{m}-{s}" for m in ("ppo", "sac") for s in SEEDS)
BASES = ("pid", "lqr")


def assess(rows: list[dict]) -> dict:
    """输入同一次实验的回合字典列表，返回逐种子判定、配对次数及共同成功均值。"""
    pool: dict[str, dict[int, dict]] = {}
    for row in rows:
        group = pool.setdefault(row["controller_id"], {})
        if row["seed"] in group:
            raise ValueError("同一策略出现重复工况")
        group[row["seed"]] = row
    if not set(LEARNED + BASES) <= pool.keys():
        raise ValueError("判定需要 PID、LQR 和六个已校准网络")
    reference = pool["pid"]
    for group in pool.values():
        if group.keys() != reference.keys() or any(
            (r["scenario"], r["initial_state"])
            != (reference[k]["scenario"], reference[k]["initial_state"])
            for k, r in group.items()
        ):
            raise ValueError("各控制器必须使用完全配对的工况和初态")
    pairs = []
    for name in LEARNED:
        for base in BASES:
            actor = pool[name]
            other = pool[base]
            shared = [
                k
                for k in actor
                if actor[k]["status"] == other[k]["status"] == "success"
            ]
            wins = sum(r["status"] == "success" for r in actor.values()) - len(shared)
            losses = sum(r["status"] == "success" for r in other.values()) - len(shared)
            # 把异常退出也算作失败，不能通过主动中止来回避越界检查。
            pair = {
                "controller": name,
                "baseline": base,
                "both": len(shared),
                "only_controller": wins,
                "only_baseline": losses,
                "neither": len(actor) - len(shared) - wins - losses,
                "passed": wins > losses
                and failures(actor) <= failures(other)
                and bounds(actor) <= bounds(other)
                and all(
                    r["reason"] == "out_of_bounds"
                    for r in actor.values()
                    if r["status"] == "failure"
                ),
                "common_means": {
                    "controller": means(actor, shared),
                    "baseline": means(other, shared),
                },
            }
            pairs.append(pair)
    return {"all_passed": all(p["passed"] for p in pairs), "pairs": pairs}


def failures(group: dict[int, dict]) -> int:
    """按种子到回合的字典 group 统计所有失败数。"""
    return sum(r["status"] == "failure" for r in group.values())


def bounds(group: dict[int, dict]) -> int:
    """按种子到回合的字典 group 统计物理越界次数。"""
    return sum(r["reason"] == "out_of_bounds" for r in group.values())


def means(group: dict[int, dict], shared: list[int]) -> dict:
    """对 group 中共同成功的种子 shared 取等权指标均值，空组不计。"""
    fields = ("rmse", "position_rmse_m", "effort", "slew_rms", "inference_us")
    return (
        {field: fmean(group[k]["metrics"][field] for k in shared) for field in fields}
        if shared
        else {}
    )
