"""倒立摆策略校准。控制时只接收观测和目标，复用 v2.3 冻结网络。"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from hashlib import sha256
from math import isfinite
from pathlib import Path

from .balance import load_balance
from .core import Controller, Vector
from .inference import FrozenPolicy, digest
from .models import make_controller
from .simulation import vector
from .study import SEEDS

ZERO = (0.0, 0.0)
SCALE = (0.20, 0.60, 0.09, 0.40)


@dataclass(frozen=True)
class Response:
    """near 和 far 是四维小偏差与大偏差响应，span 为输出倍数。

    quiet 为直立附近的可选四维系数，radius 为混合权重等于一半时的无量纲偏差。

    两组系数顺序为位置、速度、角度、角速度。乘 SI 单位的状态偏差后得到 N。
    """

    near: Vector
    far: Vector
    span: float = 1.6
    quiet: Vector = ()
    radius: float = 0.16

    def __post_init__(self) -> None:
        """检查四通道正系数和归一化尺度，拒绝非有限值。"""
        if (
            len(self.near) != 4
            or len(self.far) != 4
            or len(self.quiet) not in (0, 4)
            or not all(
                not isinstance(v, bool) and isfinite(v) and v > 0
                for v in (*self.near, *self.far, *self.quiet, self.span, self.radius)
            )
        ):
            raise ValueError("响应系数和跨度必须为有限正数")

    def coefficients(self, state: Vector) -> Vector:
        """传入四维误差元组，返回本拍的平滑插值系数元组。"""
        energy = sum((x / s) ** 2 for x, s in zip(state, SCALE, strict=True))
        weight = energy / (1 + energy)
        mid = tuple(
            a + (b - a) * weight for a, b in zip(self.near, self.far, strict=True)
        )
        if not self.quiet:
            return mid
        # 进入小偏差区后，提高对车位漂移的敏感度，不依赖回合时钟。
        blend = 1 / (1 + (energy / self.radius) ** 2)
        return tuple(k + (q - k) * blend for k, q in zip(mid, self.quiet, strict=True))


# 开发组第 7 组，六份网络共用。来源及未入选结果见决策 003。
DEFAULT = Response(
    (4.12, 7.29, 58.0, 18.0),
    (2.54, 4.52, 42.54, 10.06),
    1.6,
    (8.89, 10.09, 59.99, 15.38),
)


def slope(policy: FrozenPolicy) -> Vector:
    """用正负微扰测量 policy 在平衡点附近对四个状态的响应系数，返回元组。"""
    step = 1e-5
    values = []
    for axis in range(4):
        plus = tuple(step if i == axis else 0.0 for i in range(4))
        minus = tuple(-x for x in plus)
        gain = (policy.act(plus, ZERO)[0] - policy.act(minus, ZERO)[0]) / (2 * step)
        if not isfinite(gain) or gain <= 1e-6:
            raise ValueError("策略在直立处无法按已登记方向校准")
        values.append(gain)
    return tuple(values)


class Calibrated:
    """参数 response 决定输入缩放，network 为空时仅执行传统反馈供对照。"""

    def __init__(
        self, network: FrozenPolicy | None, response: Response = DEFAULT
    ) -> None:
        """接收冻结策略和响应系数，缓存各通道的初始斜率。"""
        self.network = network
        self.response = response
        self.gains = slope(network) if network is not None else (1.0,) * 4

    def reset(self) -> None:
        """静态策略跨回合不保存反馈历史。"""

    def act(self, observation: Vector, target: Vector) -> Vector:
        """输入状态及位置、杆角目标元组，返回单通道推力请求 (N)。"""
        x, v, angle, omega = vector(observation, 4)
        position, tilt = vector(target, 2)
        errors = (x - position, v, angle - tilt, omega)
        coeff = self.response.coefficients(errors)
        signals = tuple(e * k for e, k in zip(errors, coeff, strict=True))
        if self.network is None:
            return (sum(signals),)
        # 预留网络输出余量，减少 SAC 的 tanh 过早压缩大角度纠偏力。
        span = self.response.span
        scaled = tuple(u / (g * span) for u, g in zip(signals, self.gains, strict=True))
        (force,) = self.network.act(scaled, ZERO)
        return (span * force,)


def controller(method: str, seed: int) -> Calibrated:
    """按算法名 ppo 或 sac 和整数种子创建单个已校准策略。"""
    return Calibrated(load_balance(method, seed))


def roster() -> dict[str, Controller]:
    """返回经典基线、去掉网络的对照、原网络与新策略，每个实例单独初始化。"""
    entries: dict[str, Controller] = {
        "pid": make_controller("cartpole", "pid"),
        "lqr": make_controller("cartpole", "lqr"),
        "scheduled": Calibrated(None),
    }
    for method in ("ppo", "sac"):
        for seed in SEEDS:
            key = f"{method}-{seed}"
            network = load_balance(method, seed)
            entries[f"raw-{key}"] = network
            entries[key] = Calibrated(network)
    return entries


def fingerprint() -> str:
    """返回策略配置、观测器和每份权重的摘要，供跨平台复算前核验。"""
    return digest(
        {
            "response": asdict(DEFAULT),
            "source": {
                name: sha256(
                    Path(__file__).with_name(name).read_text(encoding="utf8").encode()
                ).hexdigest()
                for name in (
                    "precision.py",
                    "observer.py",
                    "precision_study.py",
                    "precision_score.py",
                )
            },
            "networks": [
                load_balance(m, s).sha256 for m in ("ppo", "sac") for s in SEEDS
            ],
        }
    )
