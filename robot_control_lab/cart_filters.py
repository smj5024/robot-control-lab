"""倒立摆测量回放与闭环控制共用的因果估计器。"""

from __future__ import annotations

from math import cos, sin
from typing import TYPE_CHECKING, cast

from harness.benchmarks import cartpole as ref

from .controls import LowPass
from .core import Estimator, Vector
from .linear import StateSpace
from .models._common import rk4
from .observer import _SIGMA, CartObserver
from .simulation import vector

if TYPE_CHECKING:
    from numpy import ndarray

DT = 1 / ref.CONTROL_HZ
LOWPASS_ALPHA = 0.8
ACCEL_STD = (0.03, 0.09)  # 每拍未知线加速度与角加速度，m/s²、rad/s²
MEASUREMENT_STD = _SIGMA  # 标称全量程 0.15%，依次为 m、m/s、rad、rad/s


def noise_covariances() -> tuple[ndarray, ndarray]:
    """无入参。返回标称过程、测量协方差 Q 和 R，均为 4×4 数组。"""
    import numpy as np

    # 每拍内未知加速度为常量，位置和速度误差来自同一个扰动。
    g = np.array([[DT**2 / 2, 0], [DT, 0], [0, DT**2 / 2], [0, DT]])
    q = g @ np.diag(np.square(ACCEL_STD)) @ g.T
    return q, np.diag(np.square(MEASUREMENT_STD))


def _predict_ekf(state: Vector, force: float) -> tuple[ndarray, ndarray]:
    """给定四维状态元组 state 和实加推力 force (float，N)。

    返回一拍后的状态数组及其对上拍状态的 4×4 导数，顺序为位置、速度、
    倾角、角速度，均为国际单位。
    """
    import numpy as np

    def derivative(augmented: Vector) -> Vector:
        """输入状态和导数组成的 20 维元组 augmented，返回同维时间导数。"""
        point = cast(ref.State, augmented[:4])
        motion = ref._motion(point, force)
        _, acc, omega, alpha = motion
        s = ref.FIRST_MOMENT * sin(point[2])
        c = ref.FIRST_MOMENT * cos(point[2])
        mass, inertia = ref.TOTAL_MASS, ref.PIVOT_INERTIA
        det = mass * inertia - c * c

        # 对两条耦合动力学方程求偏导。惯量矩阵对角度的导数先移到右端，
        # 再用同一逆惯量矩阵求出加速度对倾角、角速度的偏导。
        dx = c * omega**2 + s * alpha
        dr = c * ref.GRAVITY + s * acc
        dw = 2 * s * omega
        jac = np.array(
            [
                [0, 1, 0, 0],
                [0, 0, (inertia * dx - c * dr) / det, inertia * dw / det],
                [0, 0, 0, 1],
                [0, 0, (mass * dr - c * dx) / det, -c * dw / det],
            ]
        )
        # 初值导数 F 随状态一起积分，dF/dt = jac @ F。
        tangent = np.reshape(augmented[4:], (4, 4))
        return (*motion, *(jac @ tangent).ravel())

    start = (*state, *np.eye(4).ravel())
    result = rk4(start, DT, derivative)
    return np.asarray(result[:4]), np.reshape(result[4:], (4, 4))


class CartKalman:
    """倒立摆递推滤波。extended 选择非线性预测，covariance 保存后验协方差。"""

    def __init__(self, *, extended: bool = False) -> None:
        """用 extended (bool) 选择 EKF 或默认的线性 KF，无返回值。"""
        import numpy as np

        self._linear: StateSpace | None = None
        if not extended:
            a, b = ref.linear_model()
            self._linear = StateSpace(a, tuple((u,) for u in b)).discrete(DT)
        self._q, self._r = noise_covariances()
        self._eye = np.eye(4)
        self.reset()

    def reset(self) -> None:
        """无入参。丢弃上个回合的估计和不确定性，无返回值。"""
        self._state: Vector | None = None
        self.covariance = self._r.copy()

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """按四维测量 measurement 和上拍实加推力 action 更新估计。

        测量和返回值均为四维元组，依次为 m、m/s、rad、rad/s。
        action 为单元素元组 (N)，仅首拍传 None。
        """
        import numpy as np

        measured = vector(measurement, 4)
        if self._state is None:
            if action is not None:
                raise ValueError("首拍还没有上拍推力")
            # 首拍直接使用测量，后验 P=R，不重复融合这一拍。
            self._state = measured
            return measured
        if action is None:
            raise ValueError("预测需要上拍实际施加的推力")
        (force,) = vector(action, 1)

        # 两种滤波器只在预测模型及其雅可比上不同。测量矩阵均为 I。
        if self._linear is None:
            predicted, transition = _predict_ekf(self._state, force)
        else:
            transition = self._linear.A
            predicted = transition @ self._state + self._linear.B[:, 0] * force
        prior = transition @ self.covariance @ transition.T + self._q
        gain = np.linalg.solve((prior + self._r).T, prior.T).T
        corrected = predicted + gain @ (measured - predicted)

        # Joseph 形式使两项都是半正定矩阵。消除浮点运算引入的微小不对称。
        residual = self._eye - gain
        posterior = residual @ prior @ residual.T + gain @ self._r @ gain.T
        self._state = vector(tuple(corrected), 4)
        self.covariance = (posterior + posterior.T) / 2
        return self._state


def build_estimator(name: str) -> Estimator | None:
    """按 name (str) 创建独立估计器，raw 返回 None 以直接使用传感器测量。"""
    if name == "raw":
        return None
    if name == "lowpass":
        return LowPass(LOWPASS_ALPHA)
    if name == "current":
        return CartObserver()
    if name in ("kf", "ekf"):
        return CartKalman(extended=name == "ekf")
    raise ValueError(f"未知倒立摆估计器 {name}")
