"""自适应滤波只在开发组内选参，分别对照原观测器和已冻结的 q22。"""

from __future__ import annotations

from math import isfinite
from statistics import fmean

from robot_control_lab.innovation import InnovationConfig

BASES = ("current", "kf")  # kf 在本次结果中专指固定协方差方案 q22。
GOALS = ("theta_rad", "omega_rad_s", "recovery_rate", "success_rate")


def design(cfg: dict) -> dict[str, InnovationConfig]:
    """从配置 cfg 生成三轮各三个候选的编号与参数字典。"""
    d = cfg["design"]
    force, arrival = d["quiet_force_std_N"], d["arrival"]
    if len(force) != 3 or len(arrival) != 3:
        raise ValueError("每轮三个候选，共三轮")
    candidates = {
        f"a{i}{j}": InnovationConfig(q, p, d["persistence"], d["shock_std_N"])
        for i, q in enumerate(force, 1)
        for j, p in enumerate(arrival, 1)
    }
    if len(set(candidates.values())) != 9:
        raise ValueError("不允许重复候选")
    return candidates


def scores(report: dict) -> dict:
    """从开发或验证报告 report 提取每个方法的四项目标、失败数与综合均分。"""
    result = {}
    for name, row in report["all"]["closed"].items():
        pulse = report["pulse"]["closed"][name]
        errors = report["all"]["replay"][name]
        result[name] = {
            "theta_rad": errors["theta_rad"],
            "omega_rad_s": errors["omega_rad_s"],
            "recovery_rate": pulse["metric_counts"]["recovery_s"] / pulse["n"],
            "success_rate": row["success_rate"],
            "failures": row["failure"],
            "clean_misses": report["clean"]["n"]
            - report["clean"]["closed"][name]["success"],
            "points": row["points"]["total"],
        }
    return result


def improvements(data: dict, name: str) -> dict[str, float]:
    """输入方法指标表 data 与名称 name，返回相对每项更好基准的改善比例。"""
    gains = {}
    for i, field in enumerate(GOALS):
        refs = [data[b][field] for b in BASES]
        ref = min(refs) if i < 2 else max(refs)
        value = data[name][field]
        if not 0 < ref < float("inf") or not isfinite(value):
            raise ValueError("基准须为有限正数，候选指标须有限")
        gains[field] = ((ref - value) if i < 2 else (value - ref)) / ref
    return gains


def select(data: dict, names: list[str]) -> str:
    """对开发指标 data 按登记顺序 names 排名，返回唯一的受测自适应编号。"""
    if set(data) != {*BASES, *names} or len(names) != 9 or len(set(data)) != 11:
        raise ValueError("开发对照不完整")

    def rank(name: str) -> tuple:
        """对已登记编号 name 返回排序元组，先排除物理失败和无噪声退化。"""
        row = data[name]
        diff = list(improvements(data, name).values())
        return (
            -row["failures"],
            -row["clean_misses"],
            sum(v > 0 for v in diff),
            min(diff),
            fmean(diff),
            row["points"],
        )

    return max(names, key=rank)
