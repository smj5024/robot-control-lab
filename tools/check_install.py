"""在仓库外以隔离模式检查安装后的公开包，不要求 NumPy 或训练依赖。"""

import sys
from pathlib import Path

import robot_control_lab as lab
from robot_control_lab.balance import load_balance
from robot_control_lab.cases import TASKS
from robot_control_lab.models import make_controller
from robot_control_lab.observer import CartObserver
from robot_control_lab.precision import controller as calibrated
from robot_control_lab.study import WEIGHTS, _setup
from robot_control_lab.wheel_leg import WheelLeg, controller


def main() -> None:
    """确认导入位置、兼容路径、冻结推理与单拍控制。失败时退出。"""
    location = Path(lab.__file__).resolve()
    if not location.is_relative_to(Path(sys.prefix).resolve()):
        raise RuntimeError("请在安装 wheel 的独立虚拟环境使用 -I 运行")
    assert lab.P(2.0).act((1.0,), (2.0,)) == (2.0,)
    assert make_controller("cartpole", "pid").act((0.0,) * 4, (0.0, 0.0)) == (0.0,)
    manifest, policies = _setup(TASKS, True, WEIGHTS)
    for task in TASKS:
        assert len(manifest["tasks"][task]["cases"]) == 24
        for name, build in policies[task].items():
            if "-" not in name:
                continue
            sim = lab.Simulator(lab.Scenario(task, 11))
            obs, target = sim.reset()
            result = sim.step(build().act(obs, target))
            assert len(result.applied) == len(sim.plant.actions)
    for method in ("ppo", "sac"):
        for seed in (11, 22, 33):
            policy = load_balance(method, seed)
            assert policy.act((0.0,) * 4, (0.0, 0.0)) == (0.0,)
    drive = controller("raw-ppo", seed=22)
    model = WheelLeg()
    torque = drive.act(model.initial, model.reference(0))
    assert 0 < torque[0] <= 0.6
    assert len(model.advance(model.initial, torque, 0.0)) == 4
    observer = CartObserver()
    obs = observer.update((0.0, 0.0, 0.01, 0.0))
    assert calibrated("sac", 22).act(obs, (0.0, 0.0))[0] > 0
    assert {"torch", "numpy", "mujoco", "gymnasium"}.isdisjoint(sys.modules)
    print("独立安装通过，已验证经典控制与 30 份纯 Python 冻结权重。")


if __name__ == "__main__":
    main()
