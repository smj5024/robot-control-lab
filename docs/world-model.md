# 轮式世界模型能否帮助选择控制增益

在四条留出轨迹上，位姿反馈基线和模型选出的控制器均通过 4/4 回合。
各回合位置 RMSE 的均值从 45.74 mm 降至 35.34 mm，下降 22.74%。
这是 Windows CPU 上的短时开发试验。控制器仍用位姿反馈，
世界模型用于离线选择增益。结果仅适用于本次试验，尚待独立复验。

## 复算与恢复

从项目根目录运行。依赖为 `simulation` 扩展，实测 Python 3.10.0、
NumPy 1.26.4、MuJoCo 3.4.0。内置底盘无需下载外部模型。

```powershell
python -m harness.governance resume
python -m robot_control_lab.world_model --out runs/world-model-replay.json
python -m pytest tests/test_world_model.py -q
```

命令拒绝覆盖已有文件。中断后用新文件名重跑。省略 `--out` 可直接打印。
[完整结果](results/world-model.json) 保存种子、样本量、40 个回归系数、
窗口误差、各候选及配对结果。查看 `prediction` 和 `holdout_mujoco`，
先比较成功数，再比较全部回合的 `mean_position_rmse_m`。版本或平台变化
可能造成接触计算和舍入差异。无需重新采样也可复用已保存的模型。

```python
import json
from pathlib import Path

import numpy as np

from robot_control_lab.world_model import LearnedRover

saved = json.loads(Path("docs/results/world-model.json").read_text("utf-8"))
model = LearnedRover(weights=np.asarray(saved["weights"], dtype=float))
print(model.advance(model.initial, (8.0, 10.0)))
```

## 从独立轨迹学习每拍的位姿变化

每拍 50 ms，MuJoCo 积分 25 次，每次 2 ms。每回合从原点静止开始，
航向在 [−π, π] 均匀抽样。使用 NumPy `default_rng`，每五拍重采样一次
轮速均值和半差，分别均匀分布在 ±12、±6 rad/s。左右轮请求按均值减、
加半差计算，分别限幅至 ±18 rad/s。采集 `RoverSim.step` 返回的观测和
`data.ctrl` 中实际施加的指令。训练、验证按完整轨迹划分。

| 用途 | 轨迹或种子 | 回合数 | 控制拍数 |
|---|---|---:|---:|
| MuJoCo 拟合数据 | 3101 至 3112 | 12 | 1,440 |
| MuJoCo 预测验证 | 3201 至 3204 | 4 | 480 |
| 学习模型内闭环选参 | 直线、圆形，各 3 组增益 | 6 | 720 |
| MuJoCo 留出复验 | 其余四条轨迹，各 2 种策略 | 8 | 960 |

每次完整复算消耗 2,880 拍 MuJoCo 数据，即 72,000 个物理子步，
合计 144 秒仿真时间。选参的 720 拍由学习模型生成，未计入物理采样量。

状态按 x、y、航向、纵向速度 v、航向角速度 w 排列，单位使用 m、rad、s。
按轮半径 0.05 m 和轮距 0.30 m 将指令转换为理想车速与转速 V、W。
以 dv = V − v、dw = W − w 表示需求偏差。八项输入是 v、w、dv、dw、
限于 ±0.30 的 dv、dw × max(0, 1 − 2|dv|)、v × w、V × W。
这些特征近似描述加速受限时的转向响应。用正则系数 0.0001 的岭回归，
拟合车体前向和左向位移、最短弧航向增量、下一拍 v 和 w。每步用当前
航向将平移旋回世界坐标。模型限于标称平地，未学习侧滑或外扰分布。

每个预测窗口只用初始真值和实际动作序列，此后用预测状态递推。
同一长度的窗口不重叠且不跨回合。对窗口末端的二维位置距离和最短弧
角差分别取 RMSE。静止参照始终预测窗口起点。

| 时域 | 窗口数 | 位置 RMSE | 静止参照 | 航向 RMSE |
|---|---:|---:|---:|---:|
| 1 拍，0.05 s | 480 | 0.763 mm | 15.635 mm | 0.00575 rad |
| 5 拍，0.25 s | 96 | 2.476 mm | 67.980 mm | 0.02089 rad |
| 20 拍，1 s | 24 | 5.872 mm | 148.958 mm | 0.03836 rad |

## 固定候选后回到物理仿真

用公共 `Simulator` 在学习模型上跑直线和圆形，三项位姿反馈增益
（纵向 2、横向 15、航向 3）同时乘 1、1.5、2。三组都完成 2/2，
平均位置 RMSE 依次为 32.67、30.98、30.07 mm。按成功数优先、
误差次之、同分保留小倍率的规则，固定 2 倍增益后再启动留出复验。

各回合由 `rover_episode` 新建独立物理状态，初始横向误差为 0.10 m。
每个控制器只读取本拍观测和目标。持续 6 秒且未越出 ±5 m 方形区域，
末 0.5 秒每拍位置误差不超过 0.15 m、航向误差不超过 0.30 rad 时通过。
失败、超时仍计入分母及已执行步的误差。

| 留出工况 | 基线 RMSE | 2 倍增益 RMSE |
|---|---:|---:|
| S 形 | 29.72 mm | 28.05 mm |
| 急转 | 46.64 mm | 34.18 mm |
| 变速 | 29.41 mm | 25.81 mm |
| 左轮传动衰减 | 77.17 mm | 53.31 mm |

第六条参考直线的速度从 0.45 改为 0.35 m/s，以区别于首条直线。
本表已按新速度重跑。在 x ∈ [0.8, 1.4) m 路段，物理复验将左轮限幅后的
目标角速度乘 0.55。该工况的改善最大，约占四项总降幅的 57%。
本轮未比较控制能耗、抖动或硬件耐久性，不能据此替换默认增益。

## 单独对接 DreamerV3

上述结果来自岭回归。当前 Windows 环境未安装 WSL，未运行 DreamerV3。
已用本机测试检查 `DreamerRover` 的复位、十维向量、动作推进、奖励及超时。
上游 `elements.Space`、封装和训练仍需在独立环境中验证。

```python
from robot_control_lab.world_model import DreamerRover

env = DreamerRover("circle")
first = env.step({"reset": True})
step = env.step({"reset": False, "action": (8.0, 10.0)})
print(first["is_first"], step["vector"], step["reward"])
env.close()
```

在已准备好的 Linux 独立环境中，按
[DreamerV3 上游说明](https://github.com/danijar/dreamerv3#instructions)
使用 Python 3.11 或更高版本、JAX 和上游依赖，同时安装本项目的
`simulation` 扩展。记录实际使用的上游版本。参照
[环境工厂](https://github.com/danijar/dreamerv3/blob/main/dreamerv3/main.py)
在上游工作副本 `make_env` 的 `ctor` 字典里增加一项。

```python
"rover": "robot_control_lab.world_model:DreamerRover",
```

在上游仓库根目录，按其
[调试配置](https://github.com/danijar/dreamerv3/blob/main/dreamerv3/configs.yaml)
先做 256 步 CPU 接口检查。使用新的本地日志目录。

```bash
python dreamerv3/main.py --configs debug --task rover_straight \
  --run.envs 1 --run.steps 256 --seed 3401 --logdir ~/logdir/rover/{timestamp}
```

环境只开放 `rover_straight`、`rover_circle` 两个开发任务。
遵循[上游环境约定](https://github.com/danijar/dreamerv3/blob/main/embodied/envs/dummy.py)，
向量由五维当前观测和五维当前目标拼接，奖励取负的位置距离，复位奖励为零。
[动作包装器](https://github.com/danijar/dreamerv3/blob/main/embodied/core/wrappers.py)
将归一化动作映射为左右轮角速度，直接调用时传入 rad/s。超时仅置
`is_last`，越界同时置 `is_terminal`。如需开展正式比较，应在另行登记
训练预算、冻结策略和新保留工况后回到相同的 MuJoCo 引擎验证。
