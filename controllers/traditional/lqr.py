"""控制小车回到原点、摆杆回到直立点的离散 LQR。"""

from collections.abc import Mapping, Sequence
from functools import lru_cache
from math import isfinite
from numbers import Real

from harness.benchmarks.cartpole import CONTROL_HZ, linear_model


def _finite(value: object, name: str) -> float:
    """检查 value (object) 是实数并返回有限 float，name (str) 用于说明错误字段。"""
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{name} must be a finite real number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} is outside the float range") from exc
    if not isfinite(result):
        raise ValueError(f"{name} must be a finite real number")
    return result


def _dot(left: Sequence[float], right: Sequence[float]) -> float:
    """对等长浮点序列 left 和 right 求内积，返回 float。"""
    return sum(x * y for x, y in zip(left, right, strict=True))


@lru_cache(maxsize=32)
def _design_gain(q_angle: float, r_force: float) -> tuple[float, ...]:
    """用杆角代价 q_angle 和用力代价 r_force (float) 迭代离散 Riccati 方程。
    返回标称模型的单输入反馈增益元组。
    """
    a, b = linear_model()
    indices = range(4)
    # 采用与教学动画相同的前向欧拉法进行控制器设计。
    ad = [[float(i == j) + a[i][j] / CONTROL_HZ for j in indices] for i in indices]
    bd = [entry / CONTROL_HZ for entry in b]
    columns = tuple(zip(*ad, strict=True))
    diagonal = (1.0, 1.0, q_angle, 1.0)
    p = [[diagonal[i] if i == j else 0.0 for j in indices] for i in indices]

    for _ in range(2500):
        pb = [_dot(row, bd) for row in p]
        atpb = [_dot(column, pb) for column in columns]
        denominator = r_force + _dot(bd, pb)
        if not isfinite(denominator) or denominator <= 0:
            break
        gain = tuple(value / denominator for value in atpb)
        pa_columns = [[_dot(row, column) for row in p] for column in columns]
        # P_next = Q + Ad.T P Ad - (Ad.T P Bd) K.
        next_p = [
            [
                (diagonal[i] if i == j else 0.0)
                + _dot(columns[i], pa_columns[j])
                - atpb[i] * gain[j]
                for j in indices
            ]
            for i in indices
        ]
        for i in indices:
            for j in range(i):
                average = 0.5 * next_p[i][j] + 0.5 * next_p[j][i]
                next_p[i][j] = next_p[j][i] = average
        delta = max(abs(next_p[i][j] - p[i][j]) for i in indices for j in indices)
        if delta < 1e-9:
            return gain
        p = next_p
    raise ArithmeticError(
        "discrete Riccati iteration did not converge for these weights"
    )


class LQR:
    """直立 LQR。属性 gain 为四维反馈增益，Q 的对角线为 (1, 1, q_angle, 1)。"""

    def __init__(self, q_angle: float = 1.0, r_force: float = 0.1) -> None:
        """用非负 q_angle 和正 r_force (float) 求反馈增益，返回 None。"""
        q_angle = _finite(q_angle, "q_angle")
        r_force = _finite(r_force, "r_force")
        if q_angle < 0 or r_force <= 0:
            raise ValueError(
                "q_angle must be non-negative and r_force must be positive"
            )
        self.gain = _design_gain(q_angle, r_force)

    def reset(self) -> None:
        """固定反馈增益无历史状态，重置时返回 None。"""

    def act(self, observation: Mapping[str, float]) -> float:
        """读取 observation 映射中的 x、v、θ、ω（m、m/s、rad、rad/s）。
        返回水平推力请求 float，单位 N。
        """
        state = [_finite(observation[key], key) for key in ("x", "v", "theta", "omega")]
        return -_dot(self.gain, state)
