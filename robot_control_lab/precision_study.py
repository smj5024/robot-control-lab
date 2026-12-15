"""倒立摆同观测配对评测。保留原有评分，补充位置偏差与全回合统计。"""

from __future__ import annotations

import argparse
import json
from collections import Counter
from collections.abc import Iterator
from dataclasses import asdict, dataclass, replace
from math import degrees, radians
from pathlib import Path
from statistics import fmean

from . import study
from .cases import GROUPS, Scenario, build_cases
from .core import Controller, Estimator, Vector
from .metrics import measure, rms
from .models.cartpole import CartPole
from .precision_score import BASES, LEARNED, assess
from .simulation import Simulator
from .study import encode

PROTOCOL = "precision-v1"
ANGLES = (4, -4, 7, -7, 8, -8, 11, -11, 12, -12, 13, -13)
UNITS = {
    "angle_rmse_rad": "rad",
    "position_rmse_m": "m",
    "effort": "N²·s",
    "slew": "N/s",
    "inference_us": "µs",
    "saturation_rate": "1",
}


@dataclass(frozen=True)
class ReservedCartPole(CartPole):
    """保留组倒立摆。沿用 variant 和 scale，仅用 angle_deg (int，度) 改初态。"""

    angle_deg: int = 0

    @property
    def initial(self) -> Vector:
        """返回位置、速度、杆角和角速度四元组，杆角转为弧度。"""
        return 0.0, 0.0, radians(self.angle_deg), 0.0


def cases(holdout: bool) -> tuple[tuple[Scenario, int], ...]:
    """按 holdout (bool) 选择保留组或开发组，返回工况与初始角度数的配对。"""
    if not holdout:
        return tuple(
            (case, round(degrees(CartPole(case.variant).initial[2])))
            for case in build_cases("cartpole", "dev")
        )
    templates = {(c.group, c.variant): c for c in build_cases("cartpole", "test")}
    # 公共变体只有六个。第二轮沿用物理参数，角度和随机源独立登记。
    return tuple(
        (replace(templates[group, j % 6], seed=73000 + 100 * i + j), angle)
        for i, group in enumerate(GROUPS)
        for j, angle in enumerate(ANGLES)
    )


def _policies() -> tuple[dict[str, Controller], str]:
    """载入本轮策略，返回具名控制器字典和策略指纹。"""
    from . import precision

    pool = precision.roster()
    expected = {*BASES, *LEARNED, "scheduled", *("raw-" + key for key in LEARNED)}
    if set(pool) != expected:
        raise ValueError("本轮需要完整的十五种策略")
    return pool, precision.fingerprint()


def _observer() -> Estimator:
    """为每个回合创建独立的倒立摆状态估计器。"""
    from .observer import CartObserver

    return CartObserver()


def _position(trace: list[dict]) -> dict[str, float | None]:
    """用逐拍记录列表 trace 计算真实位置偏差均方根，单位 m，无采样返回空值。"""
    errors = (r["state_after"][0] - r["next_target"][0] for r in trace)
    return {"position_rmse_m": rms(errors) if trace else None}


def _episodes(
    plan: tuple[tuple[Scenario, int], ...],
    pool: dict[str, Controller],
    holdout: bool,
) -> Iterator[dict]:
    """按工况与角度表 plan、控制器字典 pool 和保留开关 holdout 产出回合记录。"""
    for case, angle in plan:
        plant = None
        if holdout:
            plant = ReservedCartPole(case.variant, case.scale, angle_deg=angle)
        for name, policy in pool.items():
            sim = Simulator(case, plant=plant, estimator=_observer())
            # 公共循环负责逐回合重置控制器，仅传入当拍观测与目标。
            yield study.episode(sim, policy, name, metric=_position)


def _aggregate(sample: list[dict], name: str, group: str) -> dict:
    """对 sample 回合列表按策略名 name 和组名 group 统计结局与等权均值。"""
    counts = Counter(row["status"] for row in sample)
    available: dict[str, int] = {}
    row = {
        "controller": name,
        "group": group,
        "n": len(sample),
        "success": counts["success"],
        "timeout": counts["timeout"],
        "failure": counts["failure"],
        "out_of_bounds": sum(r["reason"] == "out_of_bounds" for r in sample),
        "metric_counts": available,
    }
    # 失败和超时照常计入。若一拍也未执行或不足两拍，明确标注缺失量。
    keys = {"angle_rmse_rad": "rmse", "slew": "slew_rms"}
    for field in UNITS:
        key = keys.get(field, field)
        values = [r["metrics"].get(key) for r in sample]
        valid = [v for v in values if v is not None]
        available[field] = len(valid)
        row[field] = fmean(valid) if valid else None
    return row


def _summary(rows: list[dict], manifest: dict) -> dict:
    """根据回合列表 rows 与清单 manifest 返回全组及各工况的汇总字典。"""
    table = []
    for name in manifest["controllers"]:
        subset = [r for r in rows if r["controller_id"] == name]
        table.append(_aggregate(subset, name, "all"))
        for group in GROUPS:
            sample = [r for r in subset if r["scenario"] == group]
            table.append(_aggregate(sample, name, group))
    return {
        "protocol": PROTOCOL,
        "split": manifest["split"],
        "count": len(rows),
        "units": UNITS,
        "by_controller": table,
        "assessment": assess(rows)
        if set(LEARNED + BASES) <= set(manifest["controllers"])
        else None,
    }


def _check(record: dict, replay: dict) -> None:
    """核对原记录 record 和复算结果 replay，只沿用无法重现的实测耗时。"""
    trace = replay["trace"]
    for logged, step in zip(record["trace"], trace, strict=True):
        elapsed = logged.get("inference_ns")
        if type(elapsed) is not int or elapsed < 0:
            raise ValueError("推理耗时无效")
        step["inference_ns"] = elapsed
    replay["metrics"] = measure("cartpole", trace, CartPole.dt) | _position(trace)
    if encode(record) != encode(replay):
        raise ValueError("逐拍轨迹或回合指标与复算不符")


def run(out: Path, *, holdout: bool = False, verify: bool = False) -> dict:
    """在 out (Path) 新建评测或只读复算，返回各策略统计字典。

    holdout (bool) 启用已登记的保留组。verify (bool) 从原清单识别分组。
    """
    recorded = None
    if verify:
        if holdout:
            raise ValueError("复算时由原清单决定分组")
        if json.loads((out / "checksums.json").read_bytes()) != study._hashes(out):
            raise ValueError("记录摘要不符")
        recorded = json.loads((out / "manifest.json").read_bytes())
        holdout = recorded.get("split") == "holdout"

    pool, fingerprint = _policies()
    if not pool or not fingerprint:
        raise ValueError("控制器列表和策略指纹不能为空")
    plan = cases(holdout)
    manifest = {
        "protocol": PROTOCOL,
        "split": "holdout" if holdout else "dev",
        "task": "cartpole",
        "observer": "CartObserver",
        "dt": CartPole.dt,
        "steps": CartPole.steps,
        "tolerance": CartPole.tolerance,
        "controllers": list(pool),
        "fingerprint": fingerprint,
        "angles_deg": list(dict.fromkeys(angle for _, angle in plan)),
        "cases": [{**asdict(c), "angle_deg": a} for c, a in plan],
    }
    path = out / "episodes.jsonl"
    rows = []
    episodes = _episodes(plan, pool, holdout)
    if verify:
        if encode(recorded) != encode(manifest):
            raise ValueError("协议、工况或控制器指纹不符")
        with path.open(encoding="utf8") as stream:
            for line, row in zip(stream, episodes, strict=True):
                _check(json.loads(line), row)
                row.pop("trace")
                rows.append(row)
    else:
        out.mkdir(parents=True, exist_ok=False)
        (out / "manifest.json").write_text(encode(manifest), encoding="utf8")
        with path.open("x", encoding="utf8") as stream:
            for row in episodes:
                stream.write(encode(row) + "\n")
                row.pop("trace")
                rows.append(row)

    summary = _summary(rows, manifest)
    report = out / "summary.json"
    if verify:
        if report.read_text(encoding="utf8") != encode(summary):
            raise ValueError("汇总与复算不符")
    else:
        report.write_text(encode(summary), encoding="utf8")
        (out / "checksums.json").write_text(encode(study._hashes(out)), encoding="utf8")
    return summary


def main() -> None:
    """解析命令行路径，执行评测或复算并打印回合总数。"""
    parser = argparse.ArgumentParser(description=__doc__)
    paths = parser.add_mutually_exclusive_group(required=True)
    paths.add_argument("--out", type=Path, help="新建评测目录")
    paths.add_argument("--verify", type=Path, help="只读复算已有目录")
    parser.add_argument("--holdout", action="store_true", help="仅预审后启用保留组")
    args = parser.parse_args()
    if args.holdout and args.verify:
        parser.error("--holdout 仅与 --out 联用")
    result = run(
        args.verify or args.out, holdout=args.holdout, verify=bool(args.verify)
    )
    print(f"{PROTOCOL} {result['split']} 共 {result['count']} 个回合")
    for entry in result["by_controller"]:
        if entry["group"] == "all":
            print(
                "{controller} 成功 {success}/{n} 超时 {timeout} 失败 {failure}".format(
                    **entry
                )
            )
    if result["assessment"] is not None:
        print("逐种子超过 PID 和 LQR，越界不增加", result["assessment"]["all_passed"])


if __name__ == "__main__":
    main()
