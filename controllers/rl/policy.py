"""纯 Python 的策略网络、价值网络、Adam 和冻结策略加载器。

导入模块时不训练、不写文件。
"""

from __future__ import annotations

import hashlib
import json
import random
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from math import isfinite, sqrt, tanh
from pathlib import Path
from typing import Any

from harness.benchmarks.cartpole import FIELDS, FORCE_LIMIT

POLICY_METHOD = "ppo-mlp-v1"
PROTOCOL_REVISION = "benchmark-v1"
OBS_SCALE: tuple[float, float, float, float] = (1.0, 1.5, 0.5, 1.5)
OBS_CLIP = 5.0
HIDDEN_DIMS: tuple[int, int] = (16, 16)


def normalize_observation(
    observation: Mapping[str, float],
) -> tuple[float, float, float, float]:
    """将 observation (四项 SI 观测字典) 按冻结尺度归一化，返回截断后的四元组。"""
    values: list[float] = []
    for key, scale in zip(FIELDS, OBS_SCALE, strict=True):
        val = observation[key]
        if (
            isinstance(val, bool)
            or not isinstance(val, (int, float))
            or not isfinite(val)
        ):
            raise ValueError(f"RL policy requires finite SI observation '{key}'")
        scaled = float(val) / scale
        if scaled > OBS_CLIP:
            scaled = OBS_CLIP
        elif scaled < -OBS_CLIP:
            scaled = -OBS_CLIP
        values.append(scaled)
    return values[0], values[1], values[2], values[3]


def normalize_state_tuple(state: Sequence[float]) -> tuple[float, float, float, float]:
    """将 state (x、v、θ、ω 数值序列) 归一化，返回与字典接口相同的四元组。"""
    x = state[0] / OBS_SCALE[0]
    v = state[1] / OBS_SCALE[1]
    theta = state[2] / OBS_SCALE[2]
    omega = state[3] / OBS_SCALE[3]
    return (
        OBS_CLIP if x > OBS_CLIP else (-OBS_CLIP if x < -OBS_CLIP else x),
        OBS_CLIP if v > OBS_CLIP else (-OBS_CLIP if v < -OBS_CLIP else v),
        OBS_CLIP if theta > OBS_CLIP else (-OBS_CLIP if theta < -OBS_CLIP else theta),
        OBS_CLIP if omega > OBS_CLIP else (-OBS_CLIP if omega < -OBS_CLIP else omega),
    )


class ScalarMLP:
    """双层 tanh 隐藏层、单个线性输出的网络，支持解析反向传播。

    属性 in_dim、h1、h2 是层宽，w1 到 w3、b1 到 b3 是各层权重和偏置。
    """

    def __init__(
        self,
        *,
        in_dim: int = 4,
        h1: int = HIDDEN_DIMS[0],
        h2: int = HIDDEN_DIMS[1],
        w1: list[float],
        b1: list[float],
        w2: list[float],
        b2: list[float],
        w3: list[float],
        b3: float,
    ) -> None:
        """用 in_dim、h1、h2 (int) 指定输入与隐藏层宽度。

        w1、w2、w3、b1、b2 是浮点列表，b3 是标量偏置。校验后返回 None。
        """
        self.in_dim = in_dim
        self.h1 = h1
        self.h2 = h2
        if len(w1) != h1 * in_dim or len(b1) != h1:
            raise ValueError("invalid layer-1 parameter dimensions")
        if len(w2) != h2 * h1 or len(b2) != h2:
            raise ValueError("invalid layer-2 parameter dimensions")
        if len(w3) != h2:
            raise ValueError("invalid layer-3 parameter dimensions")
        self.w1 = list(w1)
        self.b1 = list(b1)
        self.w2 = list(w2)
        self.b2 = list(b2)
        self.w3 = list(w3)
        self.b3 = float(b3)

    @classmethod
    def random_init(
        cls,
        rng: random.Random,
        *,
        in_dim: int = 4,
        h1: int = HIDDEN_DIMS[0],
        h2: int = HIDDEN_DIMS[1],
        output_bound: float = 0.05,
    ) -> ScalarMLP:
        """用 rng (Random) 和 in_dim、h1、h2 (int) 初始化并返回 ScalarMLP。
        隐藏层取 Xavier 均匀分布，输出权重在 ±output_bound (float) 内均匀抽样。
        """
        lim1 = sqrt(6.0 / (in_dim + h1))
        lim2 = sqrt(6.0 / (h1 + h2))
        w1 = [rng.uniform(-lim1, lim1) for _ in range(h1 * in_dim)]
        b1 = [0.0] * h1
        w2 = [rng.uniform(-lim2, lim2) for _ in range(h2 * h1)]
        b2 = [0.0] * h2
        w3 = [rng.uniform(-output_bound, output_bound) for _ in range(h2)]
        b3 = 0.0
        return cls(
            in_dim=in_dim, h1=h1, h2=h2, w1=w1, b1=b1, w2=w2, b2=b2, w3=w3, b3=b3
        )

    def copy(self) -> ScalarMLP:
        """复制全部参数，返回权重与原实例互相独立的 ScalarMLP。"""
        return ScalarMLP(
            in_dim=self.in_dim,
            h1=self.h1,
            h2=self.h2,
            w1=self.w1.copy(),
            b1=self.b1.copy(),
            w2=self.w2.copy(),
            b2=self.b2.copy(),
            w3=self.w3.copy(),
            b3=self.b3,
        )

    def forward(self, x: Sequence[float]) -> float:
        """输入 x (浮点序列)，返回标量输出 float，省去反向传播缓存。"""
        in_dim = self.in_dim
        h1 = self.h1
        h2 = self.h2
        w1 = self.w1
        b1 = self.b1
        w2 = self.w2
        b2 = self.b2
        w3 = self.w3

        a1 = [0.0] * h1
        if in_dim == 4:
            x0, x1, x2, x3 = x[0], x[1], x[2], x[3]
            for j in range(h1):
                base = j * 4
                a1[j] = tanh(
                    b1[j]
                    + w1[base] * x0
                    + w1[base + 1] * x1
                    + w1[base + 2] * x2
                    + w1[base + 3] * x3
                )
        else:
            for j in range(h1):
                base = j * in_dim
                acc = b1[j]
                for k in range(in_dim):
                    acc += w1[base + k] * x[k]
                a1[j] = tanh(acc)

        out = self.b3
        for i in range(h2):
            base = i * h1
            acc = b2[i]
            for j in range(h1):
                acc += w2[base + j] * a1[j]
            out += w3[i] * tanh(acc)
        return out

    def forward_cache(
        self, x: Sequence[float]
    ) -> tuple[float, list[float], list[float]]:
        """输入 x (浮点序列)，返回输出值与两层激活列表组成的元组，供反向传播使用。"""
        in_dim = self.in_dim
        h1 = self.h1
        h2 = self.h2
        w1 = self.w1
        b1 = self.b1
        w2 = self.w2
        b2 = self.b2
        w3 = self.w3

        a1 = [0.0] * h1
        if in_dim == 4:
            x0, x1, x2, x3 = x[0], x[1], x[2], x[3]
            for j in range(h1):
                base = j * 4
                a1[j] = tanh(
                    b1[j]
                    + w1[base] * x0
                    + w1[base + 1] * x1
                    + w1[base + 2] * x2
                    + w1[base + 3] * x3
                )
        else:
            for j in range(h1):
                base = j * in_dim
                acc = b1[j]
                for k in range(in_dim):
                    acc += w1[base + k] * x[k]
                a1[j] = tanh(acc)

        a2 = [0.0] * h2
        out = self.b3
        for i in range(h2):
            base = i * h1
            acc = b2[i]
            for j in range(h1):
                acc += w2[base + j] * a1[j]
            val = tanh(acc)
            a2[i] = val
            out += w3[i] * val
        return out, a1, a2

    def zero_grads(self) -> list[float]:
        """按参数展开顺序生成全零梯度列表，返回 list[float]。"""
        return [0.0] * self.param_count()

    def param_count(self) -> int:
        """返回模型中权重和偏置的标量总数 int。"""
        return (
            self.h1 * self.in_dim + self.h1 + self.h2 * self.h1 + self.h2 + self.h2 + 1
        )

    def backward_accumulate(
        self,
        x: Sequence[float],
        a1: Sequence[float],
        a2: Sequence[float],
        d_out: float,
        grads: list[float],
    ) -> None:
        """根据 x、a1、a2 (输入及激活序列) 和 d_out (float，输出梯度) 反向传播。
        将参数梯度累加到 grads (浮点列表)，返回 None。
        """
        if d_out == 0.0:
            return
        in_dim = self.in_dim
        h1 = self.h1
        h2 = self.h2
        w2 = self.w2
        w3 = self.w3

        off_b1 = h1 * in_dim
        off_w2 = off_b1 + h1
        off_b2 = off_w2 + h2 * h1
        off_w3 = off_b2 + h2
        off_b3 = off_w3 + h2

        grads[off_b3] += d_out
        d_h1 = [0.0] * h1
        for i in range(h2):
            ai2 = a2[i]
            grads[off_w3 + i] += d_out * ai2
            delta2 = d_out * w3[i] * (1.0 - ai2 * ai2)
            grads[off_b2 + i] += delta2
            row_w2 = i * h1
            g_row_w2 = off_w2 + row_w2
            for j in range(h1):
                grads[g_row_w2 + j] += delta2 * a1[j]
                d_h1[j] += delta2 * w2[row_w2 + j]

        for j in range(h1):
            aj1 = a1[j]
            delta1 = d_h1[j] * (1.0 - aj1 * aj1)
            grads[off_b1 + j] += delta1
            row_w1 = j * in_dim
            for k in range(in_dim):
                grads[row_w1 + k] += delta1 * x[k]

    def flat_params(self) -> list[float]:
        """按网络层次展开权重和偏置，返回浮点数列表。"""
        return [*self.w1, *self.b1, *self.w2, *self.b2, *self.w3, self.b3]

    def load_flat_params(self, flat: Sequence[float]) -> None:
        """从 flat (按层展开的浮点序列) 恢复全部参数，返回 None。"""
        in_dim, h1, h2 = self.in_dim, self.h1, self.h2
        off_b1 = h1 * in_dim
        off_w2 = off_b1 + h1
        off_b2 = off_w2 + h2 * h1
        off_w3 = off_b2 + h2
        off_b3 = off_w3 + h2
        if len(flat) != off_b3 + 1:
            raise ValueError("flat parameter length mismatch")
        self.w1 = list(flat[0:off_b1])
        self.b1 = list(flat[off_b1:off_w2])
        self.w2 = list(flat[off_w2:off_b2])
        self.b2 = list(flat[off_b2:off_w3])
        self.w3 = list(flat[off_w3:off_b3])
        self.b3 = float(flat[off_b3])

    def to_dict(self) -> dict[str, Any]:
        """返回含各层尺寸、权重和偏置的字典，供 JSON 存储。"""
        return {
            "in_dim": self.in_dim,
            "hidden_dims": [self.h1, self.h2],
            "w1": self.w1,
            "b1": self.b1,
            "w2": self.w2,
            "b2": self.b2,
            "w3": self.w3,
            "b3": self.b3,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ScalarMLP:
        """读取 data (网络参数映射)，校验两层隐藏层尺寸并返回 ScalarMLP。"""
        hidden = data["hidden_dims"]
        if not isinstance(hidden, list) or len(hidden) != 2:
            raise ValueError("hidden_dims must be a 2-element list")
        return cls(
            in_dim=int(data["in_dim"]),
            h1=int(hidden[0]),
            h2=int(hidden[1]),
            w1=[float(v) for v in data["w1"]],
            b1=[float(v) for v in data["b1"]],
            w2=[float(v) for v in data["w2"]],
            b2=[float(v) for v in data["b2"]],
            w3=[float(v) for v in data["w3"]],
            b3=float(data["b3"]),
        )


class AdamOptimizer:
    """带全局 L2 梯度裁剪的确定性 Adam。属性 m、v 保存矩估计，step_count 记录步数。"""

    def __init__(
        self,
        param_count: int,
        *,
        beta1: float = 0.9,
        beta2: float = 0.999,
        eps: float = 1e-8,
        max_grad_norm: float = 0.5,
    ) -> None:
        """按 param_count (int) 分配缓存。beta1、beta2 为衰减系数，eps 为分母保护量，
        max_grad_norm 为梯度范数上限，四者均为 float。返回 None。
        """
        self.beta1 = beta1
        self.beta2 = beta2
        self.eps = eps
        self.max_grad_norm = max_grad_norm
        self.step_count = 0
        self.m = [0.0] * param_count
        self.v = [0.0] * param_count

    def step(self, model: ScalarMLP, grads: Sequence[float], lr: float) -> float:
        """按 grads (梯度序列)、lr (float) 更新 model (ScalarMLP) 一步。
        返回裁剪前的 L2 梯度范数 float。
        """
        grad_norm = sqrt(sum(g * g for g in grads))
        scale = 1.0
        if self.max_grad_norm > 0.0 and grad_norm > self.max_grad_norm:
            scale = self.max_grad_norm / grad_norm

        self.step_count += 1
        b1, b2, eps = self.beta1, self.beta2, self.eps
        bc1 = 1.0 - b1**self.step_count
        bc2 = 1.0 - b2**self.step_count
        step_size = lr / bc1
        inv_sqrt_bc2 = 1.0 / sqrt(bc2)

        params = model.flat_params()
        m = self.m
        v = self.v
        for i in range(len(params)):
            g = grads[i] * scale
            mi = b1 * m[i] + (1.0 - b1) * g
            vi = b2 * v[i] + (1.0 - b2) * g * g
            m[i] = mi
            v[i] = vi
            params[i] -= step_size * mi / (sqrt(vi) * inv_sqrt_bc2 + eps)
        model.load_flat_params(params)
        return grad_norm


def compute_weights_sha256(actor_dict: Mapping[str, Any]) -> str:
    """将 actor_dict (策略权重映射) 按固定格式编码，返回 SHA-256 十六进制字符串。"""
    encoded = json.dumps(actor_dict, sort_keys=True, separators=(",", ":")).encode(
        "utf-8"
    )
    return hashlib.sha256(encoded).hexdigest()


def _validate_positive_finite(value: Any, name: str) -> float:
    """按 name (str) 标注错误，验证 value (任意类型)，返回有限正数 float。"""
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not isfinite(value)
    ):
        raise ValueError(f"Policy field '{name}' must be a finite positive number")
    result = float(value)
    if result <= 0.0:
        raise ValueError(f"Policy field '{name}' must be positive")
    return result


def _validate_non_empty_str(value: Any, name: str) -> str:
    """检查 value (任意类型) 并返回非空 str，name (str) 指明报错字段。"""
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"Policy field '{name}' must be a non-empty string")
    return value


def extract_inference_config(payload: Mapping[str, Any]) -> dict[str, Any]:
    """从 payload (策略文件映射) 校验并返回完整推理配置字典。

    算法、协议及策略版本、训练种子、动作尺度、观测字段及归一化尺度、
    截断界限与策略网络共同决定版本和推理结果，缺少任何一项都会拒绝加载。
    """
    method = _validate_non_empty_str(payload.get("method"), "method")
    protocol_revision = _validate_non_empty_str(
        payload.get("protocol_revision"), "protocol_revision"
    )
    revision = _validate_non_empty_str(payload.get("revision"), "revision")
    raw_seed = payload.get("training_seed")
    if isinstance(raw_seed, bool) or not isinstance(raw_seed, int):
        raise ValueError("Policy field 'training_seed' must be an integer")
    action_scale_n = _validate_positive_finite(
        payload.get("action_scale_n"), "action_scale_n"
    )

    obs_norm = payload.get("observation_normalization")
    if not isinstance(obs_norm, Mapping):
        raise ValueError("Policy field 'observation_normalization' must be an object")
    raw_fields = obs_norm.get("fields")
    if not isinstance(raw_fields, list) or tuple(raw_fields) != FIELDS:
        raise ValueError(
            f"Policy field 'observation_normalization.fields' must match {list(FIELDS)}"
        )
    raw_scale = obs_norm.get("scale")
    if not isinstance(raw_scale, list) or len(raw_scale) != len(FIELDS):
        raise ValueError(
            "Policy field 'observation_normalization.scale' must have 4 entries"
        )
    scale = [
        _validate_positive_finite(val, f"observation_normalization.scale[{idx}]")
        for idx, val in enumerate(raw_scale)
    ]
    clip = _validate_positive_finite(
        obs_norm.get("clip"), "observation_normalization.clip"
    )

    actor_raw = payload.get("actor")
    if not isinstance(actor_raw, Mapping):
        raise ValueError("Policy field 'actor' must be an object")
    # 通过 ScalarMLP.from_dict 校验网络结构和参数有限性。
    actor = ScalarMLP.from_dict(actor_raw)
    if not all(isfinite(v) for v in actor.flat_params()):
        raise ValueError("Policy field 'actor' contains non-finite weights")

    return {
        "method": method,
        "protocol_revision": protocol_revision,
        "revision": revision,
        "training_seed": int(raw_seed),
        "action_scale_n": action_scale_n,
        "observation_normalization": {
            "fields": list(FIELDS),
            "scale": scale,
            "clip": clip,
        },
        "actor": actor.to_dict(),
    }


def compute_inference_sha256(payload: Mapping[str, Any]) -> str:
    """将 payload (策略映射) 的完整推理配置编码，返回 SHA-256 十六进制字符串。"""
    config = extract_inference_config(payload)
    encoded = json.dumps(config, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


class MLPPolicy:
    """实现公共 Policy 接口的冻结策略。属性含策略网络、训练种子、版本和观测尺度。"""

    def __init__(
        self,
        actor: ScalarMLP,
        *,
        training_seed: int,
        revision: str,
        method: str = POLICY_METHOD,
        action_scale: float = FORCE_LIMIT,
        obs_scale: Sequence[float] = OBS_SCALE,
        obs_clip: float = OBS_CLIP,
        metadata: Mapping[str, Any] | None = None,
    ) -> None:
        """传入 actor (ScalarMLP)、training_seed (int)、revision 和 method (str)。
        action_scale (float，N) 为推力倍率，obs_scale (四维序列) 和 obs_clip
        （float）用于观测归一化，metadata 为可选元数据字典。返回 None。
        """
        self._actor = actor.copy()
        self.training_seed = int(training_seed)
        self.revision = str(revision)
        self.method = str(method)
        self.action_scale = _validate_positive_finite(action_scale, "action_scale")
        if len(obs_scale) != 4:
            raise ValueError("obs_scale must have 4 elements")
        self.obs_scale = tuple(
            _validate_positive_finite(v, f"obs_scale[{i}]")
            for i, v in enumerate(obs_scale)
        )
        self.obs_clip = _validate_positive_finite(obs_clip, "obs_clip")
        self.metadata = dict(metadata) if metadata is not None else {}

    def reset(self) -> None:
        """前馈策略没有需要跨拍保留的状态，重置时返回 None。"""

    def act(self, observation: Mapping[str, float]) -> float:
        """用 observation (观测映射) 返回确定推力 float（N），运行器限幅。"""
        scaled: list[float] = []
        for key, scale in zip(FIELDS, self.obs_scale, strict=True):
            raw = observation[key]
            if (
                isinstance(raw, bool)
                or not isinstance(raw, (int, float))
                or not isfinite(raw)
            ):
                raise ValueError(f"MLPPolicy requires finite SI observation '{key}'")
            val = float(raw) / scale
            if val > self.obs_clip:
                val = self.obs_clip
            elif val < -self.obs_clip:
                val = -self.obs_clip
            scaled.append(val)
        return self.action_scale * self._actor.forward(scaled)

    def weights_sha256(self) -> str:
        """计算当前策略网络参数的 SHA-256，返回十六进制字符串。"""
        return compute_weights_sha256(self._actor.to_dict())


@dataclass(frozen=True)
class VerifiedPolicySnapshot:
    """一次读取、完整性校验通过的策略快照。

    属性包括文件、权重、推理配置摘要以及生成独立策略实例所需的参数。
    """

    path: Path
    file_sha256: str
    inference_sha256: str
    weights_sha256: str
    method: str
    protocol_revision: str
    revision: str
    training_seed: int
    action_scale_n: float
    obs_scale: tuple[float, float, float, float]
    obs_clip: float
    _actor: ScalarMLP
    metadata: Mapping[str, Any]

    def build(self) -> MLPPolicy:
        """用校验后的内存快照生成并返回全新的 MLPPolicy。"""
        return MLPPolicy(
            self._actor,
            training_seed=self.training_seed,
            revision=self.revision,
            method=self.method,
            action_scale=self.action_scale_n,
            obs_scale=self.obs_scale,
            obs_clip=self.obs_clip,
            metadata=self.metadata,
        )


def load_verified_policy_snapshot(path: Path) -> VerifiedPolicySnapshot:
    """仅读取 path (Path) 一次，核验所有推理字段和摘要后返回 VerifiedPolicySnapshot。"""
    resolved = path.resolve()
    raw_bytes = resolved.read_bytes()
    file_sha256 = hashlib.sha256(raw_bytes).hexdigest()
    payload = json.loads(raw_bytes.decode("utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"Invalid policy payload in {resolved}")

    config = extract_inference_config(payload)

    if "weights_sha256" not in payload or not isinstance(
        payload["weights_sha256"], str
    ):
        raise ValueError(
            f"Policy file {resolved} missing required field 'weights_sha256'"
        )
    actual_weights_sha = compute_weights_sha256(config["actor"])
    if actual_weights_sha != payload["weights_sha256"]:
        raise ValueError(
            f"Policy weights SHA-256 mismatch in {resolved}: "
            f"expected {payload['weights_sha256']}, got {actual_weights_sha}"
        )

    if "inference_sha256" not in payload or not isinstance(
        payload["inference_sha256"], str
    ):
        raise ValueError(
            f"Policy file {resolved} missing required field 'inference_sha256'"
        )
    actual_inference_sha = compute_inference_sha256(config)
    if actual_inference_sha != payload["inference_sha256"]:
        raise ValueError(
            f"Policy inference SHA-256 mismatch in {resolved}: "
            f"expected {payload['inference_sha256']}, got {actual_inference_sha}"
        )

    obs_norm = config["observation_normalization"]
    scale = obs_norm["scale"]
    return VerifiedPolicySnapshot(
        path=resolved,
        file_sha256=file_sha256,
        inference_sha256=actual_inference_sha,
        weights_sha256=actual_weights_sha,
        method=config["method"],
        protocol_revision=config["protocol_revision"],
        revision=config["revision"],
        training_seed=config["training_seed"],
        action_scale_n=config["action_scale_n"],
        obs_scale=(scale[0], scale[1], scale[2], scale[3]),
        obs_clip=obs_norm["clip"],
        _actor=ScalarMLP.from_dict(config["actor"]),
        metadata={k: v for k, v in payload.items() if k != "actor"},
    )


def load_policy_metadata(path: Path) -> dict[str, Any]:
    """核验 path (Path) 的权重和完整推理配置，返回元数据字典。"""
    snapshot = load_verified_policy_snapshot(path)
    return {
        **snapshot.metadata,
        "file_sha256": snapshot.file_sha256,
        "inference_sha256": snapshot.inference_sha256,
        "weights_sha256": snapshot.weights_sha256,
    }


def load_frozen_policy(path: Path) -> MLPPolicy:
    """从 path (Path) 指定的 JSON 校验并加载权重，返回冻结的 MLPPolicy。"""
    return load_verified_policy_snapshot(path).build()
