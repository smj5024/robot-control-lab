"""倒立摆的标称非线性预测与稳态卡尔曼校正。"""

from __future__ import annotations

from math import pi
from typing import cast

from harness.benchmarks import cartpole as ref

from .core import Vector
from .models._common import rk4
from .simulation import vector

# 各通道的标称测量标准差，依次为 m、m/s、rad、rad/s。
_SIGMA = (0.0072, 0.015, 0.0015 * pi, 0.03)
# 标称模型直立点按 1/15 秒零阶保持离散化，测量矩阵为单位阵。
# 假定每拍线加速度和角加速度的过程标准差为 0.03 m/s²、0.09 rad/s²。
# 预先求稳态增益，部署无需 SciPy。复算步骤见 tests/test_observer.py。
_GAIN = (
    (
        0.11062974708131644,
        0.029134467154784262,
        -0.0019164086630387898,
        -7.567611656365833e-05,
    ),
    (
        0.12645168035930673,
        0.1065712298111004,
        -0.03167224866496884,
        -0.002319600210511961,
    ),
    (
        -0.0008209286187071793,
        -0.0031259256481617286,
        0.3000484091787014,
        0.030506350069427653,
    ),
    (
        -0.0013138214681190671,
        -0.009278400842047837,
        1.2363757990567685,
        0.18484233298929426,
    ),
)


class CartObserver:
    """倒立摆状态估计。无需初始化参数，_state 仅保留上次校正后的四维估计。"""

    def __init__(self) -> None:
        """创建无历史记录的观测器。"""
        self._state: Vector | None = None

    def reset(self) -> None:
        """清空估计，下一拍从新测量开始。"""
        self._state = None

    def update(self, measurement: Vector, action: Vector | None = None) -> Vector:
        """输入当拍测量和上拍实际推力，返回校正后的四维估计元组。

        measurement 为位置、车速、杆角、角速度 (m、m/s、rad、rad/s)。
        action 为单元素推力元组 (N)，首拍传 None。缺少推力时直接使用测量。
        """
        measured = vector(measurement, 4)
        force = None if action is None else vector(action, 1)[0]
        if force is None or self._state is None:
            self._state = measured
            return measured
        # 用上拍已施加的力积分一个控制周期，不读取外力或仿真真值。
        prior = rk4(
            self._state,
            1 / ref.CONTROL_HZ,
            lambda s: ref._motion(cast(ref.State, s), force),
        )
        diff = tuple(y - x for y, x in zip(measured, prior, strict=True))
        # 突然受到外力时预测可能失准，此时立即以当前测量重新定位。
        if any(abs(e) > 4 * sig for e, sig in zip(diff, _SIGMA, strict=True)):
            self._state = measured
        else:
            self._state = tuple(
                x + sum(k * e for k, e in zip(row, diff, strict=True))
                for x, row in zip(prior, _GAIN, strict=True)
            )
        return self._state
