"""按任务选择有物理意义的性能指标，所有误差使用真实状态。"""

from __future__ import annotations

from collections.abc import Iterable
from math import atan2, ceil, cos, hypot, sin, sqrt
from statistics import fmean, pstdev

from .controls import wrap_angle
from .models.rover import FOLLOW_DISTANCE


def rms(values: Iterable[float]) -> float:
    """返回非空浮点序列 values 的均方根，单位与输入相同。"""
    return sqrt(fmean(value**2 for value in values))


def derivative(values: list[float], dt: float) -> list[float]:
    """用相邻样本和采样间隔 dt（秒）求一阶差分，返回每秒变化量。"""
    return [(b - a) / dt for a, b in zip(values[:-1], values[1:], strict=True)]


def follow_metrics(rows: list[dict], dt: float) -> dict[str, float | None]:
    """输入跟拍车轨迹和时间间隔（秒），返回距离、方位与平稳性读数。"""
    distance = []
    angle = []
    for row in rows:
        x, y, yaw, _, _ = row["state_after"]
        tx, ty, heading, _, _ = row["next_target"]
        dx = tx + FOLLOW_DISTANCE * cos(heading) - x
        dy = ty + FOLLOW_DISTANCE * sin(heading) - y
        distance.append(hypot(dx, dy) - FOLLOW_DISTANCE)
        angle.append(wrap_angle(atan2(dy, dx) - yaw))
    speed = [row["state_after"][3] for row in rows]
    turn = [row["state_after"][4] for row in rows]
    jerk = derivative(derivative(speed, dt), dt)
    return {
        "distance_rmse_m": rms(distance),
        "bearing_rmse_rad": rms(angle),
        "speed_std_m_s": pstdev(speed),
        "turn_accel_rms_rad_s2": rms(derivative(turn, dt)) if len(turn) > 1 else None,
        "jerk_rms_m_s3": rms(jerk) if jerk else None,
    }


def motor_metrics(rows: list[dict], dt: float) -> dict[str, float | None]:
    """根据转速轨迹和周期（秒）计算正反向阶跃的上升时间和超调比例。"""
    target = rows[0]["target"][0]
    fractions = [r["state_after"][0] / target for r in rows]
    crossings = [
        next((i for i, v in enumerate(fractions) if v >= level), None)
        for level in (0.1, 0.9)
    ]
    low, high = crossings
    return {
        "overshoot_ratio": max(0.0, max(fractions) - 1),
        "rise_s": None if high is None or low is None else (high - low) * dt,
    }


def measure(task: str, rows: list[dict], dt: float) -> dict[str, float | None]:
    """按任务名、已执行步骤和周期（秒）计算单回合指标字典。"""
    if not rows:
        return {}
    errors = [r["error"] for r in rows]
    controls = [r["applied"] for r in rows]
    changes = [
        sum(((x - y) / dt) ** 2 for x, y in zip(a, b, strict=True))
        for a, b in zip(controls[1:], controls[:-1], strict=True)
    ]
    last_out = max((i for i, r in enumerate(rows) if not r["stable"]), default=-1)
    pulse_end = max((i + 1 for i, r in enumerate(rows) if r["pulse"]), default=0)
    hold = ceil(0.5 / dt)
    recovery = None
    if pulse_end:
        count = 0
        for i, r in enumerate(rows[pulse_end:], start=1):
            count = count + 1 if r["stable"] else 0
            if count >= hold:
                recovery = i * dt
                break
    metrics: dict[str, float | None] = {
        "rmse": rms(errors),
        "max_error": max(errors),
        "last_error": errors[-1],
        "final_half_second_mae": fmean(errors[-hold:]) if len(errors) >= hold else None,
        "settling_s": (last_out + 1) * dt if len(rows) - last_out - 1 >= hold else None,
        "effort": sum(sum(x * x for x in u) for u in controls) * dt,
        "slew_rms": sqrt(fmean(changes)) if changes else None,
        "saturation_rate": fmean(r["saturated"] for r in rows),
        "recovery_s": recovery,
        "inference_us": fmean(r["inference_ns"] for r in rows) / 1000,
    }
    if task == "motor":
        metrics.update(motor_metrics(rows, dt))
    if task == "rover":
        metrics.update(follow_metrics(rows, dt))
    return metrics
