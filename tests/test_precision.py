"""独立核对冻结策略的增益、输出、校准参数和可复算指纹。"""

from dataclasses import replace
from math import inf, nan

import pytest

from robot_control_lab import precision as p
from robot_control_lab.balance import load_balance
from robot_control_lab.core import Vector
from robot_control_lab.inference import FrozenPolicy

PAIRS = [(method, seed) for method in ("ppo", "sac") for seed in (11, 22, 33)]
ZERO = (0.0, 0.0)


def test_locked_design() -> None:
    """按开发组确认的摘要核对估计器、评分、校准代码和策略，防止读结果后变更。"""
    expected = "29003244129b8448d4876135811bfe2d300aed45b36a6effe0b58d8cdbddcecb"
    assert p.fingerprint() == expected


def test_roster() -> None:
    """逐项核对十五种对照的名称、冻结策略和去除网络后的基线。"""
    pool = p.roster()
    names = {f"{method}-{seed}" for method, seed in PAIRS}
    assert set(pool) == {
        "pid",
        "lqr",
        "scheduled",
        *names,
        *("raw-" + n for n in names),
    }
    scheduled = pool["scheduled"]
    assert isinstance(scheduled, p.Calibrated)
    assert scheduled.network is None
    for method, seed in PAIRS:
        name = f"{method}-{seed}"
        raw = load_balance(method, seed)
        assert pool["raw-" + name] == raw
        calibrated = pool[name]
        assert isinstance(calibrated, p.Calibrated)
        assert calibrated.network == p.controller(method, seed).network == raw
        assert calibrated.response == scheduled.response


def _analytic_gain(network: FrozenPolicy) -> Vector:
    """按冻结网络 network 的权重反向求导，返回四维推力对 SI 状态的增益。"""
    # 全部偏置为零，tanh 在零点导数为 1。由输出向输入逐层乘权重。
    gain: Vector = (1.0,)
    for layer in reversed(network.layers):
        assert not any(layer.bias)
        gain = tuple(
            sum(a * b for a, b in zip(gain, column, strict=True))
            for column in zip(*layer.weight, strict=True)
        )
    # 还原输入、输出量程，排除最后两路目标通道。
    (force,) = network.layout.actions
    return tuple(
        gain[i] * (force.high - force.low) / (axis.high - axis.low)
        for i, axis in enumerate(network.layout.states)
    )


@pytest.mark.parametrize(("method", "seed"), PAIRS)
def test_calibration(method: str, seed: int) -> None:
    """按算法名和整数种子，比较解析斜率、数值斜率及自定四通道反馈增益。"""
    network = load_balance(method, seed)
    assert p.slope(network) == pytest.approx(_analytic_gain(network), rel=1e-6)
    wanted = (2.0, 4.0, 37.0, 11.0)
    response = p.Response(wanted, wanted, span=1.25)
    actor = p.Calibrated(network, response)
    for axis, expected in enumerate(wanted):
        delta = 1e-6
        state = tuple(delta if j == axis else 0.0 for j in range(4))
        (force,) = actor.act(state, ZERO)
        assert force / delta == pytest.approx(expected, rel=1e-6)


def test_zero_and_symmetry() -> None:
    """对非零目标验证零误差零推力，镜像速度与偏差产生相反推力。"""
    target = (0.25, -0.03)
    for name, actor in p.roster().items():
        if name.startswith("raw-"):
            continue  # 原网络直接使用目标通道，校准策略才显式扣除目标。
        actor.reset()
        assert actor.act((target[0], 0.0, target[1], 0.0), target) == (0.0,)
        actor.reset()
        (right,) = actor.act((0.29, 0.03, 0.02, 0.04), target)
        actor.reset()
        (left,) = actor.act((0.21, -0.03, -0.08, -0.04), target)
        assert right > 0
        assert left == pytest.approx(-right)


def test_schedule() -> None:
    """核对小误差、过渡区和静区反馈，控制量按各轴偏差乘系数相加。"""
    near = (1.0, 2.0, 3.0, 4.0)
    far = (3.0, 4.0, 5.0, 6.0)
    quiet = (4.0, 6.0, 7.0, 8.0)
    response = p.Response(near, far)
    assert response.coefficients((0.0,) * 4) == near
    state = (p.SCALE[0], 0.0, 0.0, 0.0)
    assert response.coefficients(state) == pytest.approx((2.0, 3.0, 4.0, 5.0))
    quiet_response = replace(response, quiet=quiet, radius=1.0)
    assert quiet_response.coefficients((0.0,) * 4) == quiet
    assert quiet_response.coefficients(state) == pytest.approx((3.0, 4.5, 5.5, 6.5))
    assert p.Calibrated(None, quiet_response).act(state, ZERO) == pytest.approx(
        (3 * state[0],)
    )


@pytest.mark.parametrize(
    "changes",
    [
        {"near": (1.0,) * 3},
        {"far": (1.0,) * 5},
        {"quiet": (1.0,)},
        {"near": (1.0, 1.0, nan, 1.0)},
        {"far": (1.0, 1.0, 1.0, inf)},
        {"quiet": (1.0, -1.0, 1.0, 1.0)},
        {"span": 0.0},
        {"span": nan},
        {"radius": -0.1},
        {"radius": inf},
    ],
)
def test_reject_bad_response(changes: dict) -> None:
    """向合法配置注入 changes 字典中的异常参数，确认构造时即拒绝。"""
    with pytest.raises(ValueError):
        replace(p.DEFAULT, **changes)


@pytest.mark.parametrize("scale", [0.0, -1.0])
def test_reject_flat_or_inverted_network(scale: float) -> None:
    """以 scale 倍缩放输出层权重，拒绝无响应或方向相反的网络。"""
    raw = load_balance("ppo", 11)
    head = raw.layers[-1]
    weights = tuple(tuple(scale * x for x in row) for row in head.weight)
    layers = (*raw.layers[:-1], replace(head, weight=weights))
    with pytest.raises(ValueError):
        p.Calibrated(replace(raw, layers=layers))


def test_fingerprint(monkeypatch: pytest.MonkeyPatch) -> None:
    """用临时替换分别修改响应和单份权重摘要，验证指纹稳定且能识别变化。"""
    original = p.fingerprint()
    assert len(bytes.fromhex(original)) == 32
    assert p.fingerprint() == original
    with monkeypatch.context() as patch:
        patch.setattr(p, "DEFAULT", replace(p.DEFAULT, span=p.DEFAULT.span * 1.2))
        assert p.fingerprint() != original

    def altered(method: str, seed: int) -> FrozenPolicy:
        """按算法名和种子返回冻结策略，仅替换一份策略的权重摘要。"""
        policy = load_balance(method, seed)
        if (method, seed) == ("sac", 33):
            return replace(policy, sha256="0" * 64)
        return policy

    monkeypatch.setattr(p, "load_balance", altered)
    assert p.fingerprint() != original
