"""Discrete LQR for the upright cart-pole at the origin."""

from collections.abc import Mapping, Sequence
from functools import lru_cache
from math import isfinite
from numbers import Real

from harness.benchmarks.cartpole import CONTROL_HZ, linear_model


def _finite(value: Real, name: str) -> float:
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
    return sum(x * y for x, y in zip(left, right, strict=True))


@lru_cache(maxsize=32)
def _design_gain(q_angle: float, r_force: float) -> tuple[float, ...]:
    """Iterate the scalar-input discrete Riccati equation for the nominal linear plant."""
    a, b = linear_model()
    indices = range(4)
    # Forward Euler is the discretization used to design the animation's controller.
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
    raise ArithmeticError("discrete Riccati iteration did not converge for these weights")


class LQR:
    """Upright regulation with Q=diag(1,1,q_angle,1) and scalar R=r_force."""

    def __init__(self, q_angle: float = 1.0, r_force: float = 0.1) -> None:
        q_angle = _finite(q_angle, "q_angle")
        r_force = _finite(r_force, "r_force")
        if q_angle < 0 or r_force <= 0:
            raise ValueError("q_angle must be non-negative and r_force must be positive")
        self.gain = _design_gain(q_angle, r_force)

    def reset(self) -> None:
        """This fixed state-feedback controller carries no history between samples."""

    def act(self, observation: Mapping[str, float]) -> float:
        """Request force in N from x (m), v (m/s), theta (rad) and omega (rad/s)."""
        state = [_finite(observation[key], key) for key in ("x", "v", "theta", "omega")]
        return -_dot(self.gain, state)
