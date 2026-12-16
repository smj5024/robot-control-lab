# 用中文调参

输入一句目标，先在固定的开发集比较，再决定是否采用候选。命令只写新的 JSON 文件，代码里的默认参数和正式评测均保持不变。

## 先看一次跟拍实验

本次要求是“跟拍时平稳一些，不要突然加速”。用小车的位姿反馈控制器 `pose`，分别运行原参数和 9 个候选。每份参数使用相同的 24 个开发工况，合计 240 回合。包含直线、圆弧、S 形、突然转向、加减速和低速直线。

| 指标 | 原参数 | 选中候选 | 变化 |
|---|---:|---:|---:|
| 成功回合 | 24/24 | 24/24 | 持平 |
| 越界回合 | 0 | 0 | 持平 |
| 跟拍点位置 RMSE | 3.884 cm | 3.996 cm | +2.88% |
| 纵向加速度变化率 RMS | 8.342 m/s³ | 8.340 m/s³ | −0.03% |
| 转向角加速度 RMS | 1.386 rad/s² | 1.236 rad/s² | −10.78% |
| 进入并保持稳定的平均时间 | 0.467 s | 0.473 s | +0.006 s |

第一轮把航向增益从 3 降到 2.55，随后将横向增益从 15 降到 13.8 和 13.248。
纵向增益保持 2。转向改善明显，纵向变化很小。标称、噪声、参数和扰动组的
位置误差分别增加 3.42%、3.23%、2.28%、2.84%。误差限制针对全开发集。
候选已保存，默认增益仍保持原值，画面质量和正式集效果待验证。

第一条命令生成的 `runs/rover.json` 记录每轮增益、误差、拒绝原因和工况摘要。

## 运行与恢复

安装核心包后，以下命令可分别运行。再次实验请换一个输出文件名，避免覆盖记录。

```shell
python -m robot_control_lab.tuning --task rover --method pose --request "跟拍时平稳一些，不要突然加速" --out runs/rover.json
python -m robot_control_lab.tuning --task cartpole --method lqr --request "把 LQR 的角度权重 Q 调大一倍" --out runs/cartpole.json
python -m robot_control_lab.tuning --task motor --method pi --request "kp=0.37" --out runs/motor.json
python -m robot_control_lab.tuning --restore runs/rover.json --out runs/original.json
```

“调大一倍”和“翻倍”都表示乘 2。“调大 20%”表示乘 1.2。“设为 2”表示赋值 2。一次只指定一个目标或参数。支持四个模型的经典控制器，电机 LQI、双旋翼 LQR 还需安装 `linear` 可选依赖。

```python
from pathlib import Path

from robot_control_lab.models import defaults
from robot_control_lab.tuning import load_controller

print(defaults("rover", "pose"))  # 查出可调参数名和默认值
path = Path("runs/rover.json")
candidate = load_controller(path)
original = load_controller(path, original=True)
```

## 如何选择候选

- 本地解析器识别平稳、跟紧、更快稳定、减少超调、降低用力和增强抗扰。也可向 `tune(..., parser=解析函数)` 传入可信的本地函数，接收请求、任务名和控制器名三个字符串，返回 `Intent`。只接收调参目标和参数值。
- 仅用 `build_cases(task, "dev")` 的 4 类工况，每类 6 例。每轮围绕上次选中参数一次改一项，前三轮的步长依次为 15%、8%、4%。每轮最多 3 项，最多 3 轮。显式指令只测 1 项。所有参数限制在各自默认值的 0.25 到 4 倍内。
- 始终与最初的参数比较。成功数不能减少，越界数不能增加，全开发集跟踪 RMSE 最多增加 5%。提前越界的缺失拍按最终误差和 10 倍容差的较大值补算，避免短轨迹获得较低误差。
- 通过上面三项后，平稳模式要求两项 RMS 都不高于原值。把各项除以原值再等权平均，选择得分更低的候选。小车每 0.05 秒采样一次，纵向速度的两次差分得到加速度变化率，航向角速度的一次差分得到转向角加速度，起始加速度按零计算。电机只有转速变化率的变化一项。
- 其他目标分别比较跟踪误差、连续稳定所需时间、超调峰值、实际控制量平方积分或外扰组误差。显式修改只受范围与稳定、误差要求限制。没有合格候选就保留原参数。
- 每次尝试都写入参数、变化量、测量值或失败原因，记录带有 SHA-256 摘要。中断时保留已写入的记录，只有完整结果才能加载。恢复命令从原始参数另存一份，不改历史。

此处只搜索经典控制器参数。[电机 PI 与 PPO 补偿试验](explore.md) 另行比较控制组合、奖励系数和网络宽度。正式评测及替换默认配置另行审核。
