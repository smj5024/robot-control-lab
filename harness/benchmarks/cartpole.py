"""非线性小车倒立摆。杆角从直立点量起，向右为正。"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from math import cos, isfinite, pi, radians, sin, sqrt
from typing import Any, Literal, cast

CONTROL_HZ = 15
PHYSICS_HZ = 750
DURATION_S = 6
CART_MASS = 1.0
POLE_MASS = 0.1
HALF_LENGTH = 0.5
GRAVITY = 9.8
TOTAL_MASS = CART_MASS + POLE_MASS
FIRST_MOMENT = POLE_MASS * HALF_LENGTH
PIVOT_INERTIA = 4 * POLE_MASS * HALF_LENGTH**2 / 3
FORCE_LIMIT = 10.0
TRACK_LIMIT = 2.4
ANGLE_LIMIT = pi / 2
FIELDS = ("x", "v", "theta", "omega")
STABLE_LIMITS = (0.02, 0.05, radians(1), radians(5))
DWELL_STEPS = 375
HORIZON_STEPS = DURATION_S * PHYSICS_HZ
SUBSTEPS = PHYSICS_HZ // CONTROL_HZ
PHYSICS_DT = 1 / PHYSICS_HZ
State = tuple[float, float, float, float]


def protocol_parameters(*, allow_disturbance: bool = False) -> dict[str, Any]:
    """给定外扰开关 allow_disturbance (bool)，返回物理常量与验收阈值字典。"""
    disturbance_desc = (
        "optional scalar horizontal cart force (N) "
        "superposed after ±10 N motor saturation"
        if allow_disturbance
        else "none"
    )
    return {
        "cart_mass_kg": CART_MASS,
        "pole_mass_kg": POLE_MASS,
        "pole_half_length_m": HALF_LENGTH,
        "pole_pivot_inertia_kg_m2": PIVOT_INERTIA,
        "gravity_m_s2": GRAVITY,
        "control_hz": CONTROL_HZ,
        "physics_hz": PHYSICS_HZ,
        "duration_s": DURATION_S,
        "integrator": "RK4 with zero-order-held force",
        "force_limit_n": FORCE_LIMIT,
        "track_limit_m": TRACK_LIMIT,
        "angle_limit_rad": ANGLE_LIMIT,
        "stable_abs_limits_si": dict(zip(FIELDS, STABLE_LIMITS, strict=True)),
        "stable_final_physics_steps": DWELL_STEPS,
        "target_si": [0.0, 0.0, 0.0, 0.0],
        "observation_noise": "optional additive (m, m/s, rad, rad/s)",
        "external_disturbance": disturbance_desc,
    }


def linear_model() -> tuple[tuple[State, ...], State]:
    """返回直立静止点连续模型的雅可比矩阵 A 与输入列 B 的元组，输入力单位为 N。"""
    determinant = TOTAL_MASS * PIVOT_INERTIA - FIRST_MOMENT**2
    cart_angle = -(FIRST_MOMENT**2) * GRAVITY / determinant
    pole_angle = TOTAL_MASS * FIRST_MOMENT * GRAVITY / determinant
    a = (
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, cart_angle, 0.0),
        (0.0, 0.0, 0.0, 1.0),
        (0.0, 0.0, pole_angle, 0.0),
    )
    b = (0.0, PIVOT_INERTIA / determinant, 0.0, -FIRST_MOMENT / determinant)
    return a, b


def _motion(state: State, force: float) -> State:
    """输入 state (四维状态元组) 和 force (float，N)，返回连续状态导数元组。"""
    _, velocity, angle, spin = state
    sine, cosine = sin(angle), cos(angle)
    coupling = FIRST_MOMENT * cosine
    determinant = TOTAL_MASS * PIVOT_INERTIA - coupling**2
    horizontal = force + FIRST_MOMENT * sine * spin**2
    torque = FIRST_MOMENT * GRAVITY * sine
    return (
        velocity,
        (PIVOT_INERTIA * horizontal - coupling * torque) / determinant,
        spin,
        (TOTAL_MASS * torque - coupling * horizontal) / determinant,
    )


def _offset(s: State, derivative: State, dt: float) -> State:
    """将 s (状态元组) 沿 derivative (导数元组) 外推 dt (float，秒)，返回中间状态。"""
    return (
        s[0] + dt * derivative[0],
        s[1] + dt * derivative[1],
        s[2] + dt * derivative[2],
        s[3] + dt * derivative[3],
    )


def _rk4(s: State, force: float) -> State:
    """固定 force (float，N)，从 s (四维元组) 积分一个物理步，返回新状态元组。"""
    dt = PHYSICS_DT
    a = _motion(s, force)
    b = _motion(_offset(s, a, dt / 2), force)
    c = _motion(_offset(s, b, dt / 2), force)
    d = _motion(_offset(s, c, dt), force)
    result = tuple(
        s[i] + dt * (a[i] + 2 * b[i] + 2 * c[i] + d[i]) / 6 for i in range(4)
    )
    return cast(State, result)


def is_in_stable_band(state: State) -> bool:
    """输入 state (SI 制四维元组)，返回各项是否同时在直立稳定带内的 bool。"""
    return all(
        abs(value) <= limit for value, limit in zip(state, STABLE_LIMITS, strict=True)
    )


class CartPole:
    """小车倒立摆。dt 为控制周期，action_limits 为推力范围，observation_fields
    指定位置、车速、杆角和角速度的顺序。首次运行需先 reset。
    默认教学模式拒绝外扰。启用外扰时在电机限幅后叠加外力，用力指标只计算电机力。
    """

    dt = 1 / CONTROL_HZ
    action_limits = (-FORCE_LIMIT, FORCE_LIMIT)
    observation_fields = FIELDS

    def __init__(self, *, allow_disturbance: bool = False) -> None:
        """用 allow_disturbance (bool) 选定是否允许额外水平力，返回 None。"""
        self._allow_disturbance = bool(allow_disturbance)

    def reset(self, initial_state: tuple[float, ...]) -> None:
        """从 initial_state (四维元组) 重置状态与计分，返回 None。"""
        if len(initial_state) != 4 or not all(map(isfinite, initial_state)):
            raise ValueError(
                "initial_state requires four finite SI values (x, v, theta, omega)"
            )
        x, v, theta, omega = initial_state
        self._state: State = (x, v, theta, omega)
        self._steps = 0
        self._dwell = 0
        self._angle_sq_sum = 0.0
        self._force_sq_integral = 0.0
        self._had_disturbance = False
        self._disturbance_end_steps: int | None = None
        self._recovery_dwell = 0
        self._recovery_time: float | None = None

    def observe(self, noise: tuple[float, ...]) -> dict[str, float]:
        """给真值叠加 noise (空元组或四维 SI 误差元组)，返回观测字典。"""
        if not noise:
            return dict(zip(FIELDS, self._state, strict=True))
        if len(noise) != 4 or not all(map(isfinite, noise)):
            raise ValueError("observation noise requires four finite SI offsets")
        return {field: self._state[i] + noise[i] for i, field in enumerate(FIELDS)}

    def snapshot(self) -> dict[str, float]:
        """返回状态真值、物理步数、时刻、稳定时长、角度平方和与用力积分字典。"""
        return {
            **self.observe(()),
            "physics_steps": self._steps,
            "time_s": self._steps / PHYSICS_HZ,
            "stable_dwell_s": self._dwell / PHYSICS_HZ,
            "angle_sq_sum": self._angle_sq_sum,
            "force_sq_integral": self._force_sq_integral,
        }

    def advance(self, applied_action: float, disturbance: tuple[float, ...]) -> None:
        """用 applied_action (float，限幅后电机力) 和 disturbance (空元组或单个外力)
        推进到下一控制拍或首个终止物理步。两种力单位均为 N，向右为正，返回 None。
        """
        if not self._allow_disturbance:
            if disturbance:
                raise ValueError(
                    "this development benchmark has no external disturbance"
                )
            disturbance_force = 0.0
        else:
            if not disturbance:
                disturbance_force = 0.0
            elif len(disturbance) == 1 and isfinite(disturbance[0]):
                disturbance_force = float(disturbance[0])
            else:
                raise ValueError(
                    "disturbance must be empty or a single finite horizontal force (N)"
                )
        if not -FORCE_LIMIT <= applied_action <= FORCE_LIMIT:
            raise ValueError("advance expects a finite, already limited cart force")
        if self._steps >= HORIZON_STEPS or self.outcome() is not None:
            raise ValueError("cannot advance a completed cart-pole episode")
        total_force = applied_action + disturbance_force
        pulse_active = disturbance_force != 0.0
        if pulse_active:
            self._had_disturbance = True
            self._recovery_dwell = 0
        for _ in range(SUBSTEPS):
            self._state = _rk4(self._state, total_force)
            self._steps += 1
            self._angle_sq_sum += self._state[2] ** 2
            self._force_sq_integral += applied_action**2 * PHYSICS_DT
            in_band = is_in_stable_band(self._state)
            if in_band:
                self._dwell += 1
            else:
                self._dwell = 0
            if pulse_active:
                self._disturbance_end_steps = self._steps
                self._recovery_dwell = 0
            elif self._had_disturbance and self._recovery_time is None:
                if in_band:
                    self._recovery_dwell += 1
                    if (
                        self._recovery_dwell >= DWELL_STEPS
                        and self._disturbance_end_steps is not None
                    ):
                        self._recovery_time = (
                            self._steps - self._disturbance_end_steps
                        ) / PHYSICS_HZ
                else:
                    self._recovery_dwell = 0
            if self.outcome() is not None or self._steps == HORIZON_STEPS:
                break

    def outcome(self) -> tuple[Literal["success", "failure"], str] | None:
        """返回成功或越界状态与原因的元组，尚未判定则返回 None，由运行器处理超时。"""
        if abs(self._state[0]) > TRACK_LIMIT:
            return "failure", "cart_out_of_bounds"
        if abs(self._state[2]) > ANGLE_LIMIT:
            return "failure", "pole_out_of_bounds"
        if self._steps == HORIZON_STEPS and self._dwell >= DWELL_STEPS:
            return "success", "stable_at_horizon"
        return None

    def score(
        self,
        status: str,
        reason: str,
        initial: Mapping[str, float],
        trace: Sequence[Mapping[str, Any]],
    ) -> dict[str, float | None]:
        """接收 status、reason (str)、initial (初态映射)、trace (逐拍记录序列)。
        返回按全部执行物理步计算的指标字典，包含首次越界步。
        """
        return {
            "tracking_error": sqrt(self._angle_sq_sum / self._steps)
            if self._steps
            else None,
            "control_effort": self._force_sq_integral,
            "recovery_time": self._recovery_time,
        }


class DisturbedCartPole(CartPole):
    """允许外部水平脉冲的倒立摆，沿用父类的时钟、限幅与观测顺序。"""

    def __init__(self) -> None:
        """打开额外水平力通道，返回 None。"""
        super().__init__(allow_disturbance=True)
