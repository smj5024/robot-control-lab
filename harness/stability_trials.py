"""在首次恢复后复制闭环，隔离后续测量噪声与恢复时已有的估计误差。"""

from __future__ import annotations

from collections import deque
from copy import deepcopy
from dataclasses import asdict, replace
from math import sqrt
from statistics import pvariance
from typing import cast

from robot_control_lab.brake_mpc import BrakeConfig, BrakeMPC
from robot_control_lab.cart_mpc import AppliedEstimate, CartMPC, MPCConfig
from robot_control_lab.core import Vector
from robot_control_lab.simulation import Simulator
from robot_control_lab.speed_guard import SpeedGuard

from .benchmarks.cartpole import STABLE_LIMITS
from .estimation_cases import IdealChannels, Sample
from .estimation_score import HOLD
from .jitter_selection import design
from .mpc_trials import baseline
from .servo_cases import Start, Trial
from .stability_cases import quiet

METHODS = ("g13", "m33", "b12")
END = Start.steps
OFF = END // 3 + max(1, END // 20)
WINDOW = 45
MASKS = {"theta": (2,), "pole": (2, 3), "clean": (0, 1, 2, 3), "sync": (0, 1, 2, 3)}


class Extended(Start):
    """同一动力学额外观察 45 拍，steps 仅用于已过外力阶段的计时。"""

    steps = END + WINDOW


class Probe(Simulator):
    """开发专用仿真器，trial 给出原始激励，sensor 可按通道关闭测量噪声。"""

    def __init__(self, trial: Trial, observer: AppliedEstimate) -> None:
        """以开发工况 trial 和共用估计器 observer 初始化，拒绝正式工况。"""
        if trial.case.split != "dev" or trial.case.actuator_delay:
            raise ValueError("仅支持无执行延迟的开发诊断")
        self.trial = trial
        super().__init__(trial.case, plant=trial.plant, estimator=observer)

    def _sample(self, applied: Vector | None = None) -> tuple[Vector, Vector]:
        """传入上一拍实加力 applied（N），返回状态估计和参考元组。"""
        if self.index == 0:
            self.sensor = IdealChannels(self.trial, ())
        return super()._sample(applied)

    def extend(self) -> None:
        """无入参。原外力结束后才延长时限，并关闭后续外力，保留传感器与历史。"""
        if self.index != OFF:
            raise ValueError("延长时刻错误")
        self.case = replace(self.case, pulse=0.0)
        plant = Extended(**asdict(self.trial.plant))
        self.plant = self.task = plant
        self.reference = plant.reference


def mode(control: SpeedGuard | CartMPC, state: Vector, raw: float, before: int) -> str:
    """由 control、估计 state、反馈力 raw（N）和前次冲突数 before 复核限速路径。"""
    if isinstance(control, SpeedGuard):
        return "guard"
    if not control.active:
        return "lqr"
    # 与冻结的 CartMPC 保护分支一致。此实验的参考位置始终为零。
    if control.cfg.margin and any(
        abs(x) >= limit
        for x, limit in zip((*state, raw), (0.04, 0.07, 0.018, 0.08, 0.8), strict=True)
    ):
        return "bypass"
    return "conflict" if control.soft_misses > before else "planned"


class Loop:
    """单条闭环，sim、obs、control 分别保存物理仿真、滤波和控制记忆。"""

    def __init__(self, sample: Sample, name: str, params: dict) -> None:
        """按开发样本 sample、方法名 name 和冻结参数表 params 初始化闭环。"""
        policy, a12 = baseline()
        self.obs = AppliedEstimate(a12)
        self.sim = Probe(sample.trial, self.obs)
        cfg = MPCConfig(**params["m33"])
        self.control: SpeedGuard | CartMPC
        if name == "g13":
            self.control = SpeedGuard(policy, self.obs, design()["g13"])
        elif name == "m33":
            self.control = CartMPC(policy, self.obs, cfg)
        elif name == "b12":
            self.control = BrakeMPC(policy, self.obs, cfg, BrakeConfig(**params[name]))
        else:
            raise ValueError("未登记的方法")
        self.state, self.target = self.sim.reset()
        self.history: deque[float] = deque(maxlen=HOLD)

    def fork(self, branch: str) -> Loop:
        """按诊断名 branch 返回独立闭环副本，已采样的当拍保留原观测。"""
        clone = deepcopy(self)
        cast(IdealChannels, clone.sim.sensor).axes = MASKS[branch]
        if branch == "sync":
            # 仅此诊断组校正一次均值。协方差、模式概率、上拍力及原先验不动。
            clone.state = clone.obs._state = clone.sim.state
        return clone

    def forecast(self, raw: float, request: float) -> dict:
        """用当前反馈 raw、请求力 request（N）及滤波历史返回预警量字典。"""
        obs, control = self.obs, self.control
        previous = obs.previous or 0.0
        prior = obs.prior or self.state
        correction = raw - control.base.act(prior, self.target)[0]
        av, b = obs.a[1], obs.b[1]
        drift = av @ self.state
        mu = abs(float(drift + b * request))
        # 只作排序，平静模型假设下的标准差不保证实际覆盖概率。
        sigma = sqrt(float(av @ obs.covariance @ av + obs._q[1, 1]))
        self.history.append(obs.z)
        return dict(
            speed=abs(self.state[1]),
            prediction=mu,
            sigma=sigma,
            risk=mu + 1.645 * sigma,
            previous=abs(previous),
            command=abs(request),
            correction=abs(correction),
            energy=control.energy if isinstance(control, CartMPC) else None,
            innovation=pvariance(self.history),
        )

    def step(self) -> dict:
        """无入参。推进一拍，返回决策前观测、控制量与物理步进后的评分字段。"""
        sim, obs, control = self.sim, self.obs, self.control
        state = self.state
        before = control.soft_misses if isinstance(control, CartMPC) else 0
        raw = control.base.act(state, self.target)[0]
        request = control.act(state, self.target)
        path = mode(control, state, raw, before)
        scores = self.forecast(raw, request[0])
        previous = obs.previous or 0.0
        minimum = None
        if isinstance(control, CartMPC) and control.active:
            cfg = control.cfg
            # 保持原力差和扶杆余量，若交集为空则无可行指令。
            low = max(-10.0, previous - cfg.limit, raw - cfg.margin)
            high = min(10.0, previous + cfg.limit, raw + cfg.margin)
            if low <= high:
                drift = float(obs.a[1] @ state)
                best = max(low, min(high, -drift / obs.b[1]))
                minimum = abs(float(drift + obs.b[1] * best))
        measurement = sim.measurement
        result = sim.step(request)
        self.state, self.target = result.observation, result.target
        if sim.index == OFF:
            sim.extend()
        flags = tuple(
            abs(x) > s for x, s in zip(result.state, STABLE_LIMITS, strict=True)
        )
        return dict(
            estimate=state,
            measurement=measurement,
            raw=raw,
            path=path,
            scores=scores,
            minimum=minimum,
            applied=result.applied[0],
            delta=result.applied[0] - previous,
            pulse=result.disturbance,
            after=result.state,
            outside=flags,
            stable=not any(flags),
            failed=result.terminated,
        )


def starts(trace: list[dict]) -> list[int]:
    """从逐拍记录 trace 返回外力结束后连续达标的所有起点（已完成拍数）。"""
    return [
        k
        for k in range(OFF + HOLD, min(END, len(trace)) + 1)
        if all(s["stable"] for s in trace[k - HOLD : k])
    ]


def run_case(sample: Sample, name: str, params: dict) -> dict:
    """给定样本 sample、方法名 name 和参数表 params，返回原轨迹及各去噪轨迹。"""
    loop = Loop(sample, name, params)
    trace: list[dict] = []
    forks: dict[str, list[dict]] = {}
    while not loop.sim.done:
        trace.append(loop.step())
        k = len(trace)
        if (
            sample.group == "pulse"
            and name != "g13"
            and not forks
            and OFF + HOLD <= k <= END
            and all(s["stable"] for s in trace[-HOLD:])
        ):
            for label in MASKS:
                clone = loop.fork(label)
                steps = []
                for _ in range(WINDOW):
                    if clone.sim.done:
                        break
                    steps.append(clone.step())
                forks[label] = steps
    return dict(
        case_id=sample.key,
        controller_id=name,
        block=sample.block,
        trace=trace,
        forks=forks,
        starts=starts(trace),
    )


def compare(sample: Sample, *, params: dict) -> list[dict]:
    """以外力样本 sample 和冻结参数表 params 返回各方法的受扰与无外力记录。"""
    return [
        run_case(s, name, params) for s in (sample, quiet(sample)) for name in METHODS
    ]
