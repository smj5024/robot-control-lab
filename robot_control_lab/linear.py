"""按需加载 NumPy、SciPy 的矩阵控制与状态估计工具。"""

from __future__ import annotations

from collections.abc import Sequence
from math import isfinite
from typing import TYPE_CHECKING

from .core import Vector

if TYPE_CHECKING:
    from numpy import ndarray

Matrix = Sequence[Sequence[float]]


def _array(data: Matrix | Vector | ndarray, shape: tuple[int, ...]) -> ndarray:
    """将 data (矩阵或向量) 转成给定 shape (整数 tuple) 的有限实数数组。"""
    import numpy as np

    result = np.array(data, dtype=float, copy=True)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f"需要形状为 {shape} 的有限实数数组")
    return result


def _cost(data: Matrix | ndarray, size: int, *, positive: bool = False) -> ndarray:
    """校验 size (int) 阶 data 矩阵并返回副本，positive (bool) 要求正定。"""
    import numpy as np

    result = _array(data, (size, size))
    if not np.allclose(result, result.T, rtol=1e-10, atol=1e-12):
        raise ValueError("代价或协方差矩阵必须对称")
    smallest = np.linalg.eigvalsh(result)[0]
    if smallest < -1e-12 or (positive and smallest <= 0):
        raise ValueError("矩阵不符合正定或半正定要求")
    return result


class StateSpace:
    """状态方程。A、B 属性分别是状态和输入矩阵，dt 为离散周期或 None。"""

    def __init__(
        self, a: Matrix | ndarray, b: Matrix | ndarray, dt: float | None = None
    ) -> None:
        """传入 a (n×n)、b (n×m) 和 dt (float，秒，None 表示连续)，返回 None。"""
        import numpy as np

        if dt is not None and (not isfinite(dt) or dt <= 0):
            raise ValueError("离散采样周期必须为有限正数")
        if np.ndim(a) != 2 or np.ndim(b) != 2 or not len(a) or not len(b[0]):
            raise ValueError("A 与 B 需为非空矩阵")
        self.A = _array(a, (len(a), len(a)))
        self.B = _array(b, (len(a), len(b[0])))
        self.dt = dt

    def discrete(self, dt: float) -> StateSpace:
        """将连续模型按 dt (float，秒) 零阶保持离散化，返回新 StateSpace。"""
        import numpy as np
        from scipy.linalg import expm

        if self.dt is not None or not isfinite(dt) or dt <= 0:
            raise ValueError("需要连续模型和正的离散周期")
        n, m = self.B.shape
        # 矩阵指数的右上角直接给出 Bd，含积分项的奇异 A 也可使用。
        block = np.zeros((n + m, n + m))
        block[:n, :n] = self.A
        block[:n, n:] = self.B
        matrix = expm(block * dt)
        return StateSpace(matrix[:n, :n], matrix[:n, n:], dt)

    def evaluate(self, state: Vector, action: Vector) -> Vector:
        """输入 state、action (浮点数 tuple)，返回连续导数或离散下一拍状态。"""
        n, m = self.B.shape
        values = self.A @ _array(state, (n,)) + self.B @ _array(action, (m,))
        return tuple(map(float, values))


class LQR:
    """线性二次调节器。属性 gain 为反馈矩阵，bias 为平衡点输入向量。"""

    def __init__(
        self,
        system: StateSpace,
        q: Matrix | ndarray,
        r: Matrix | ndarray,
        bias: Vector | None = None,
    ) -> None:
        """用 system (StateSpace)、q (n×n)、r (m×m) 和 bias (m 元组) 求增益。

        按 system.dt 选择连续或离散 Riccati 方程，返回 None。
        """
        import numpy as np
        from scipy.linalg import solve_continuous_are, solve_discrete_are

        a, b = system.A, system.B
        n, m = b.shape
        state_cost = _cost(q, n)
        action_cost = _cost(r, m, positive=True)
        if system.dt is None:
            p = solve_continuous_are(a, b, state_cost, action_cost)
            self.gain = np.linalg.solve(action_cost, b.T @ p)
        else:
            p = solve_discrete_are(a, b, state_cost, action_cost)
            self.gain = np.linalg.solve(action_cost + b.T @ p @ b, b.T @ p @ a)
        self.bias = np.zeros(m) if bias is None else _array(bias, (m,))

    def reset(self) -> None:
        """固定增益无回合历史，返回 None。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """用 observation 与 target (n 元组) 计算平衡点附近的 m 维请求。"""
        size = (self.gain.shape[1],)
        error = _array(observation, size) - _array(target, size)
        return tuple(map(float, self.bias - self.gain @ error))


class LQI:
    """离散积分状态反馈。属性 C 选择跟踪量，integral 保存累计跟踪误差。"""

    def __init__(
        self,
        system: StateSpace,
        c: Matrix,
        q: Matrix,
        qi: Matrix,
        r: Matrix,
        limits: Matrix | None = None,
    ) -> None:
        """传入离散 system (StateSpace) 和输出矩阵 c (p×n)。

        q、qi、r 为代价矩阵。limits 可选，每个动作上下限各一列。返回 None。
        """
        import numpy as np
        from scipy.linalg import block_diag

        if system.dt is None or not len(c):
            raise ValueError("LQI 需要离散系统和至少一个被跟踪量")
        self.dt = system.dt
        n, m = system.B.shape
        p = len(c)
        self.C = _array(c, (p, n))
        # 增广状态采用 ∫(Cx - r)dt，跟踪目标只进入积分支路。
        a_aug = np.block(
            [
                [system.A, np.zeros((n, p))],
                [self.C * self.dt, np.eye(p)],
            ]
        )
        b_aug = np.vstack((system.B, np.zeros((p, m))))
        augmented = StateSpace(a_aug, b_aug, self.dt)
        cost = block_diag(_cost(q, n), _cost(qi, p))
        self.gain = LQR(augmented, cost, r).gain
        self.limits = None if limits is None else _array(limits, (m, 2))
        if self.limits is not None and np.any(self.limits[:, 0] >= self.limits[:, 1]):
            raise ValueError("控制量下限应低于上限")
        self.integral = np.zeros(p)

    def reset(self) -> None:
        """清零累计跟踪误差，返回 None。"""
        self.integral.fill(0.0)

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入状态 observation (n 元组)、输出目标 target (p 元组)，返回 m 维请求。"""
        import numpy as np

        p, n = self.C.shape
        x = _array(observation, (n,))
        reference = _array(target, (p,))
        command = -self.gain @ np.concatenate((x, self.integral))
        delta = self.dt * (self.C @ x - reference)
        # 若积分增量会使已饱和的任一轴继续向外，暂停积分，允许反向恢复。
        if self.limits is not None:
            lo, hi = self.limits.T
            du = -self.gain[:, n:] @ delta
            if np.any(((command >= hi) & (du > 0)) | ((command <= lo) & (du < 0))):
                return tuple(map(float, command))
        self.integral += delta
        return tuple(map(float, command))


class KalmanFilter:
    """离散线性卡尔曼滤波。属性 state、covariance 为当前状态估计与协方差。"""

    def __init__(
        self,
        system: StateSpace,
        h: Matrix,
        q: Matrix,
        r: Matrix,
        initial: Vector,
        covariance: Matrix,
    ) -> None:
        """传入离散模型 system、观测矩阵 h 和过程、测量噪声协方差 q、r。

        initial (n 元组) 和 covariance (n×n) 设置初始先验，返回 None。
        """
        if system.dt is None or not len(h):
            raise ValueError("卡尔曼滤波需要离散模型和观测矩阵")
        n, m = system.B.shape
        self.system = system
        self.H = _array(h, (len(h), n))
        self.Q = _cost(q, n)
        self.R = _cost(r, len(h), positive=True)
        self._initial = _array(initial, (n,))
        self._prior = _cost(covariance, n)
        self._zero = (0.0,) * m
        self.reset()

    def reset(self) -> None:
        """恢复初始状态及协方差，返回 None。"""
        self.state = self._initial.copy()
        self.covariance = self._prior.copy()
        self._first = True

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入 measurement (p 元组) 和上一拍 action (m 元组，默认零)。

        首拍只校正先验，之后先预测再校正，返回 n 元组的状态估计。
        """
        import numpy as np

        z = _array(measurement, (len(self.H),))
        u = _array(self._zero if action is None else action, (len(self._zero),))
        x, p = self.state, self.covariance
        if not self._first:
            a, b = self.system.A, self.system.B
            x = a @ x + b @ u
            p = a @ p @ a.T + self.Q
        ph = p @ self.H.T
        gain = np.linalg.solve(self.H @ ph + self.R, ph.T).T
        self.state = x + gain @ (z - self.H @ x)
        # Joseph 形式减少舍入导致的协方差非对称。
        residual = np.eye(len(x)) - gain @ self.H
        self.covariance = residual @ p @ residual.T + gain @ self.R @ gain.T
        self._first = False
        return tuple(map(float, self.state))
