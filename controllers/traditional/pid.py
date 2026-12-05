"""Cascaded position PID and upright-angle PD for a cart-pole."""

from collections.abc import Mapping
from dataclasses import asdict, dataclass
from math import isfinite, radians

from harness.benchmarks.cartpole import CONTROL_HZ, FORCE_LIMIT


@dataclass(frozen=True)
class PIDGains:
    """Outer gains in rad/m, rad/(m·s), rad·s/m; inner gains in N/rad, N·s/rad."""

    position_kp: float = 0.111
    position_ki: float = 0.00444
    position_kd: float = 0.148
    angle_kp: float = 44.3
    angle_kd: float = 8.6
    tilt_limit_rad: float = radians(12.0)

    def __post_init__(self) -> None:
        for name, value in asdict(self).items():
            if type(value) not in (int, float) or not isfinite(value) or value < 0:
                raise ValueError(f"{name} must be a finite, non-negative gain or limit")
        if self.angle_kp == 0 or self.tilt_limit_rad == 0:
            raise ValueError("angle_kp and tilt_limit_rad must be positive")


class PID:
    """Regulate the cart at zero and the pole upright using named SI observations."""

    def __init__(self, gains: PIDGains | None = None) -> None:
        self.gains = PIDGains() if gains is None else gains
        self.reset()

    def parameters(self) -> dict[str, float | str]:
        """Return the gains and control settings used for this run, in SI units."""
        return {
            **asdict(self.gains),
            "dt_s": 1.0 / CONTROL_HZ,
            "antiwindup_force_limit_n": FORCE_LIMIT,
            "structure": "position PID, angle PD; derivative on measured v and omega",
            "antiwindup": "conditional integration for tilt and actuator saturation",
        }

    def reset(self) -> None:
        """Clear accumulated position error (metre-seconds) before each episode."""
        self._position_integral = 0.0

    def act(self, observation: Mapping[str, float]) -> float:
        """Return the requested horizontal force (N); the runner applies actuator limits."""
        gains = self.gains
        if not all(isfinite(observation[key]) for key in ("x", "v", "theta", "omega")):
            raise ValueError("PID requires finite SI observations (x, v, theta, omega)")
        position_error = -observation["x"]
        angle = observation["theta"]
        damping = gains.angle_kd * observation["omega"]
        tilt_base = gains.position_kp * position_error - gains.position_kd * observation["v"]

        def targets(integral: float) -> tuple[float, float]:
            raw_tilt = tilt_base + gains.position_ki * integral
            limited_tilt = max(-gains.tilt_limit_rad, min(gains.tilt_limit_rad, raw_tilt))
            return raw_tilt, gains.angle_kp * (angle - limited_tilt) + damping

        proposed_integral = self._position_integral + position_error / CONTROL_HZ
        raw_tilt, force = targets(proposed_integral)
        # An increase in desired tilt reduces the request for positive cart force.
        tilt_increment = gains.position_ki * position_error / CONTROL_HZ
        pushes_tilt_out = abs(raw_tilt) > gains.tilt_limit_rad and raw_tilt * tilt_increment > 0
        pushes_force_out = abs(force) > FORCE_LIMIT and force * tilt_increment < 0
        if pushes_tilt_out or pushes_force_out:
            _, force = targets(self._position_integral)
        elif gains.position_ki:
            self._position_integral = proposed_integral
        return force
