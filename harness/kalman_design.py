"""用线性模型提出九组常量协方差，再只凭非线性开发组实测选优。"""

from __future__ import annotations

from dataclasses import asdict, astuple
from statistics import fmean

import numpy as np
from scipy.linalg import solve_discrete_are, solve_discrete_lyapunov
from scipy.optimize import minimize

from robot_control_lab.cart_filters import DT, noise_covariances
from robot_control_lab.kalman_noise import CartNoise
from robot_control_lab.linear import StateSpace
from robot_control_lab.regulators import MatrixLQR

from .benchmarks.cartpole import STABLE_LIMITS, linear_model
from .kalman_cases import settings

BASES = ("current", "kf", "ekf")
POLE = ("theta_rad", "omega_rad_s")


def model() -> StateSpace:
    """无入参。返回与原线性 KF 一致的 15 Hz 零阶保持离散系统。"""
    a, b = linear_model()
    return StateSpace(a, tuple((x,) for x in b)).discrete(DT)


def theory(plant: StateSpace, policy: MatrixLQR, noise: CartNoise) -> np.ndarray:
    """按离散模型 plant、固定反馈 policy 和候选 noise 返回四个线性设计指标。

    依次为白噪声下摆角及角速度估计方差、真实状态归一化方差之和、
    脉冲引起的归一化误差能量。只用于生成参数，不充当实测成绩。
    """
    a, b = plant.A, plant.B
    q, r = noise.matrices(b)
    identity = np.eye(4)
    prior = solve_discrete_are(a.T, identity, q, r)
    gain = np.linalg.solve((prior + r).T, prior.T).T
    residual = identity - gain

    # 联合状态为 [真实状态, 估计减真值]。测量噪声的真实方差固定为标称值，
    # 避免候选通过调小自己假设的 R，虚构出更干净的测量。
    bk = b @ np.asarray(policy.gain).reshape(1, 4)
    system = np.block([[a - bk, -bk], [np.zeros_like(a), residual @ a]])
    injection = np.vstack([np.zeros_like(a), gain])
    sigma = injection @ noise_covariances()[1] @ injection.T
    covariance = solve_discrete_lyapunov(system, sigma)
    scales = np.array(STABLE_LIMITS)
    state_cost = np.sum(np.diag(covariance)[:4] / scales**2)

    # 未知水平力不出现在估计器的输入中。单位脉冲持续 4 拍，观察其后 2 秒。
    impact = np.vstack([b, -residual @ b]).ravel()
    delta: np.ndarray = np.zeros(8)
    energy = 0.0
    for step in range(34):
        delta = system @ delta
        if step < 4:
            delta += impact
        energy += float(np.sum((delta / np.tile(scales, 2)) ** 2))
    return np.array([covariance[6, 6], covariance[7, 7], state_cost, energy])


def design(policy: MatrixLQR) -> dict:
    """输入冻结 LQR 实例 policy，返回三轮各三个常量设计及线性搜索记录。"""
    cfg = settings()["design"]
    plant = model()
    reference = theory(plant, policy, CartNoise())
    proposals = {}

    def search(start: CartNoise, weight: float, size: int) -> tuple[CartNoise, dict]:
        """从 start 出发，以脉冲权重 weight 优化末 size 项，返回参数和迭代信息。"""
        initial = np.asarray(astuple(start))
        bounds = np.log(cfg["bounds"][-size:])

        def decode(logs: np.ndarray) -> CartNoise:
            """将对数坐标 logs 还原为物理标准差和倍率，返回完整参数。"""
            values = np.concatenate([initial[:-size], np.exp(logs)])
            return CartNoise(*map(float, values))

        def loss(logs: np.ndarray) -> float:
            """对数参数 logs 的线性设计损失，估计和真实状态各占一半，另计外力。"""
            theta, omega, state, pulse = theory(plant, policy, decode(logs)) / reference
            return float(0.25 * (theta + omega) + 0.5 * state + weight * pulse)

        result = minimize(
            loss,
            np.log(initial[-size:]),
            bounds=bounds,
            method="L-BFGS-B",
            options={"maxiter": cfg["iterations"], "eps": 1e-5},
        )
        if not np.isfinite(result.fun):
            raise ValueError("协方差设计损失非有限")
        history = {
            "iterations": int(result.nit),
            "evaluations": int(result.nfev),
            "converged": bool(result.success),
            "reason": str(result.message),
            "weight": weight,
            "loss": float(result.fun),
        }
        return decode(result.x), history

    starts = [CartNoise(0.003, 0.009, force) for force in cfg["force_std_N"]]
    for stage in (1, 2, 3):
        for i, weight in enumerate(cfg["impulse_weights"]):
            info: dict = {}
            if stage > 1:
                starts[i], info = search(starts[i], weight, 3 if stage == 2 else 6)
            name = f"q{stage}{i + 1}"
            proposals[name] = {
                "noise": asdict(starts[i]),
                "search": info,
                "linear_ratios": (
                    theory(plant, policy, starts[i]) / reference
                ).tolist(),
            }
    return proposals


def select(report: dict, names: list[str]) -> dict:
    """按开发组 report 和候选顺序 names 返回入选编号、各项损失和排除理由。"""
    if len(names) != 9 or len(set(names)) != 9 or set(names).intersection(BASES):
        raise ValueError("应提供九组独立编号")
    cfg = settings()["design"]
    noise = report["noise"]
    baseline = noise["replay"]["kf"]
    scores = {}
    for name in ["kf", *names]:
        reasons = []
        full = report["all"]["closed"]
        clean = report["clean"]["closed"]
        pulse = report["pulse"]["closed"]
        if full[name]["failure"] > full["kf"]["failure"]:
            reasons.append("物理失败或控制异常增加")
        if clean[name]["success"] < clean["kf"]["success"]:
            reasons.append("无噪声通过数下降")
        row = pulse[name]
        missed = row["recovery_missing"]
        if missed > pulse["kf"]["recovery_missing"]:
            reasons.append("外力恢复例数减少")
        for key in POLE:
            if noise["replay"][name][key] > cfg["pure_noise_limit"] * baseline[key]:
                reasons.append(f"{key} 纯噪声估计误差超过限制")

        angle = fmean(
            report[group]["replay"][name][key] / report[group]["replay"]["kf"][key]
            for group in ("noise", "changed", "pulse")
            for key in POLE
        )
        # 90 拍中脉冲在第 34 拍末结束，未恢复回合以观察截止时长计入。
        observed = row["metrics"]["recovery_s"] or 0.0
        recovery = (missed + (row["n"] - missed) * observed / (56 * DT)) / row["n"]
        unsuccessful = 1 - noise["closed"][name]["success_rate"]
        cost = 1 - full[name]["points"]["total"] / 100
        scores[name] = {
            "excluded": reasons,
            "pole": angle,
            "recovery": recovery,
            "unsuccessful": unsuccessful,
            "cost": cost,
            "loss": 0.30 * angle + 0.20 * recovery + 0.25 * (unsuccessful + cost),
        }
    eligible = [key for key in scores if not scores[key]["excluded"]]
    best = min(eligible, key=lambda name: scores[name]["loss"])
    return {"selected": best, "criteria": scores}
