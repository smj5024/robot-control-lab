"""串级位置 PID、摆角 PD 控制器。"""

from collections.abc import Mapping
from dataclasses import asdict, dataclass
from math import isfinite, radians

from harness.benchmarks.cartpole import CONTROL_HZ, FORCE_LIMIT


@dataclass(frozen=True)
class PIDGains:
    """内外环增益和目标倾角限制，参数与属性均为 float。

    外环增益单位为 rad/m、rad/(m·s)、rad·s/m，内环为 N/rad、N·s/rad。
    tilt_limit_rad 为允许的最大目标倾角（rad）。
    """

    position_kp: float = 0.111
    position_ki: float = 0.00444
    position_kd: float = 0.148
    angle_kp: float = 44.3
    angle_kd: float = 8.6
    tilt_limit_rad: float = radians(12.0)

    def __post_init__(self) -> None:
        """检查增益和角度限制，拒绝负值及无效的内环参数，返回 None。"""
        for name, value in asdict(self).items():
            if type(value) not in (int, float) or not isfinite(value) or value < 0:
                raise ValueError(f"{name} must be a finite, non-negative gain or limit")
        if self.angle_kp == 0 or self.tilt_limit_rad == 0:
            raise ValueError("angle_kp and tilt_limit_rad must be positive")


class PID:
    """小车回中、摆杆直立的串级控制器。属性 gains 为增益，位置积分按回合保存。"""

    def __init__(self, gains: PIDGains | None = None) -> None:
        """用 gains (PIDGains 或 None) 配置双环并清零积分，返回 None。"""
        self.gains = PIDGains() if gains is None else gains
        self.reset()

    def parameters(self) -> dict[str, float | str]:
        """返回本回合使用的 SI 制增益、采样周期和抗饱和设置字典。"""
        return {
            **asdict(self.gains),
            "dt_s": 1.0 / CONTROL_HZ,
            "antiwindup_force_limit_n": FORCE_LIMIT,
            "structure": "position PID, angle PD; derivative on measured v and omega",
            "antiwindup": "conditional integration for tilt and actuator saturation",
        }

    def reset(self) -> None:
        """回合开始前清零位置误差积分（m·s），返回 None。"""
        self._position_integral = 0.0

    def act(self, observation: Mapping[str, float]) -> float:
        """用 observation (四维 SI 观测映射) 返回请求水平力 float（N），运行器限幅。"""
        gains = self.gains
        if not all(isfinite(observation[key]) for key in ("x", "v", "theta", "omega")):
            raise ValueError("PID requires finite SI observations (x, v, theta, omega)")
        position_error = -observation["x"]
        angle = observation["theta"]
        damping = gains.angle_kd * observation["omega"]
        tilt_base = (
            gains.position_kp * position_error - gains.position_kd * observation["v"]
        )

        def targets(integral: float) -> tuple[float, float]:
            """用 integral (float，m·s) 返回限幅前倾角与请求力 (rad, N)。"""
            raw_tilt = tilt_base + gains.position_ki * integral
            limited_tilt = max(
                -gains.tilt_limit_rad, min(gains.tilt_limit_rad, raw_tilt)
            )
            return raw_tilt, gains.angle_kp * (angle - limited_tilt) + damping

        proposed_integral = self._position_integral + position_error / CONTROL_HZ
        raw_tilt, force = targets(proposed_integral)
        # 调高目标倾角会减小向右的推力请求，抗饱和时需考虑这个负号。
        tilt_increment = gains.position_ki * position_error / CONTROL_HZ
        pushes_tilt_out = (
            abs(raw_tilt) > gains.tilt_limit_rad and raw_tilt * tilt_increment > 0
        )
        pushes_force_out = abs(force) > FORCE_LIMIT and force * tilt_increment < 0
        if pushes_tilt_out or pushes_force_out:
            _, force = targets(self._position_integral)
        elif gains.position_ki:
            self._position_integral = proposed_integral
        return force
