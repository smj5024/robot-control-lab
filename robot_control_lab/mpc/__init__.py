"""单输入、多状态线性预测控制。安装 linear 依赖后可独立使用。"""

from .controller import LinearMPC, Tuning
from .prediction import Prediction

__all__ = ["LinearMPC", "Prediction", "Tuning"]
