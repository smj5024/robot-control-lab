# 电机开发试验能否用 PPO 补偿 PI

本轮保留原 PI。三组组合策略都通过了 16 个选参工况，但最小的转速
RMSE 仍比 PI 高 0.00539 rad/s。按试验规则，余下 8 个工况只复验
原 PI，结果为 8/8。一次短训练和单个种子不足以判断更长训练的效果。

## 一轮实测

| 方案 | 隐藏层 | 总电压惩罚系数 | 训练拍数 | 开发成功数 | 转速 RMSE（rad/s） |
|---|---|---:|---:|---:|---:|
| 原 PI | 无 | 无 | 0 | 16/16 | 5.27149 |
| PI 加 PPO 残差 | 32、32 | 0.020 | 512 | 16/16 | 5.28854 |
| 减小动作惩罚 | 32、32 | 0.005 | 512 | 16/16 | 5.28828 |
| 减少每层神经元 | 16、16 | 0.020 | 512 | 16/16 | 5.27688 |

这三项分别检验引入学习补偿、减少电压惩罚以鼓励跟踪、缩小网络以适应
低采样量。后两项以第一组组合策略为参照，各改一个条件。
[完整记录](results/explore-v2.json) 含配置、消耗、种子、三份推理权重、
开发指标和拒绝原因。无越界和超时。复验时原 PI 转速 RMSE 为
9.76862 rad/s，复验目标转速比选参组高，两组数值不直接比较。

## 预算、边界和判定

- 仅执行一次单线程 CPU 搜索，训练种子 4101。每组采样 512 拍，共
  1,536 拍。PPO 每 128 拍更新，批量 64、4 轮、学习率 0.003、双层
  tanh，初始对数标准差 −1。使用 Windows、PyTorch 2.7.1+cpu 和
  Stable-Baselines3 2.7.1。每组只取末次策略，不在中途反复挑选。
- 训练使用 `TrainingEnv` 的 24 个电机训练工况，每回合重置 PI。
  PI 的比例和积分增益为 0.36 和 3。PPO 残差按电压量程乘 0.15，
  最多补偿 ±1.8 V，与 PI 相加后限于 ±12 V。两者都只读当拍观测和目标。
  原奖励的动作项为 −0.02 × (总电压 / 12 V)²。仅第二组将系数改为
  0.005，其他训练项、开发评分和正式协议保持原值。
- 只从电机开发集划出选参与复验两组。标称、噪声、参数偏差和外扰四类
  各取 ±30、±45 rad/s 选参，共 16 例。各类的 ±60 rad/s 共 8 例
  留到冻结之后。训练、选参、复验的工况种子不重叠。未调用正式评测集。
- 复用调参模块的逐例测量及跟踪判定。提前越界的剩余拍按末误差和
  10 倍容差中较大者补算。成功数不能减少，越界数不能增加，RMSE
  必须严格低于原 PI。合格者中取 RMSE 最低的一组，同分取先登记者。
- 先把入选编号和策略写入磁盘，再从文件构建新控制器复验。复验若未
  满足同一规则，回退原 PI，不再用这 8 例挑第二名。若没有合格候选，
  `frozen` 和 `confirmation.accepted` 均为空，仅复验原版。
  本轮选参 64 回合，独立复验 8 回合。开发集复验不代替独立审核。

## 运行和恢复

在项目根目录复算已有结果。复算只使用标准库和项目代码，检查文件摘要、
工况、网络布局、用量和全部成功训练的策略，再核对入选与复验结果。
浮点 RMSE 允许 1e−10 相对或 1e−12 绝对的求和差异。

```powershell
python -m robot_control_lab.explore --verify docs/results/explore-v2.json
python -m pytest tests/test_explore.py -q
```

需要重新训练时使用安装了 `train` 扩展的环境和新文件名。每次命令都会
启用独立的一轮预算。已有输出不会覆盖。候选出现数值或训练错误时，
记录异常和已消费拍数。中断时保留最近写入的记录，未完成的文件不能加载。

```powershell
$env:OMP_NUM_THREADS = "1"
$env:OPENBLAS_NUM_THREADS = "1"
$env:MKL_NUM_THREADS = "1"
python -m robot_control_lab.explore --out runs/explore-motor.json
```

```python
from pathlib import Path

from robot_control_lab.explore import load_controller

path = Path("docs/results/explore-v2.json")
selected = load_controller(path)
original = load_controller(path, original=True)
```

返回的实例互相独立。文件只保存推理权重，重新训练需从头运行。
