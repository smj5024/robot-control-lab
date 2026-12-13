"""在没有科学计算和训练依赖的解释器中使用基础库。"""

import subprocess
import sys
from pathlib import Path


def test_minimal_import() -> None:
    """关闭 site-packages 后导入控制器，逐拍验证标量输出与复位。"""
    code = """from robot_control_lab import PID, LowPass, wrap_angle
pid = PID(1, ki=0.5, dt=0.1)
assert pid.act((0.0,), (1.0,)) == (1.05,)
pid.reset()
assert pid.integral == 0
assert LowPass(0.5).update((1.0, -1.0)) == (1.0, -1.0)
assert abs(wrap_angle(6.28)) < 0.01
"""
    subprocess.run(
        [sys.executable, "-B", "-S", "-c", code],
        cwd=Path(__file__).resolve().parents[1],
        check=True,
    )
