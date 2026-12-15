# PPO、SAC 的向量动作实验

这批实验对比统一步数下的小型策略。原有倒立摆教学 PPO 和三个历史权重仍由 `controllers.rl` 负责。

## 纠偏后的倒立摆

安装 train 扩展后，按以下命令训练六个网络、对照初值并跑原组。
恢复训练时第一条加 `--resume`。同目录仅恢复本机生成、参数匹配的断点。
训练初值采用 LQR，推理不依赖 LQR。开发检查点与留出组见
[倒立摆实验说明](decisions/002-balance.md)。

```shell
python -m robot_control_lab.balance_training --out runs/balance
python tools/balance_initial.py --trained runs/balance
python -m robot_control_lab compare --task cartpole --balance-weights runs/balance --out runs/check
python -m robot_control_lab verify runs/check --balance-weights runs/balance
```

## 在本机复现 v2.2

以下为历史训练入口。使用内置旧权重复跑时给 compare 加 `--legacy`。
指定 `--weights` 也会按旧版读取。

在项目根目录激活训练环境。开发时使用 Python 3.10、NumPy 1.26.4、Gymnasium 1.2.3、Stable-Baselines3 2.7.1、PyTorch 2.7.1 CPU。先做一次短训练估算耗时。

```powershell
python -m robot_control_lab.training --out runs/smoke --tasks motor --methods ppo sac --steps 128 --seeds 11
python -m robot_control_lab.training --out runs/train-v2 --steps 32768
```

第二条命令依次训练电机、差速车、双旋翼和倒立摆。每个模型各跑 PPO、SAC，种子为 11、22、33，共生成 24 个 JSON。若中断，给同一条命令追加 `--resume`。程序会恢复上一次完整训练段，已完成的模型核对后沿用原快照，仅缺失的 JSON 从断点恢复。每批使用独立目录，避免同时写同一份断点。

只推理时，直接加载导出的 JSON 即可。输入顺序和每一维的物理单位见策略的 `layout`。

```python
from pathlib import Path
from robot_control_lab.inference import load_policy

policy = load_policy(Path("runs/train-v2/motor-ppo-11.json"))
policy.reset()
(voltage,) = policy.act((0.0, 0.0), (30.0,))  # 转速、电流、目标转速 → 电压
```

## 训练条件与选模

- 训练和开发使用公共 `build_cases` 的不同分组，训练过程只读 `train`、`dev`。每回合均匀随机抽一个训练工况，动力学、传感器和执行器由公共 Simulator 推进。
- 将观测和目标逐轴按通道范围映射到 [−1, 1]，再拼为输入。动作网络两层各 32 个 tanh 单元。PPO 使用裁剪到 [−1, 1] 的均值，SAC 使用 tanh 后的均值，再逐通道换回物理单位。
- PPO 每 128 步更新 4 轮，批量 64，学习率 0.003，初始对数标准差 −1。SAC 回放池 8192 条，预热 64 步，此后每 4 步更新一次，批量 64，学习率 0.001。其余参数使用上述 SB3 版本默认值。
- 令 e 为本拍结束时真实跟踪误差除以任务容差，a 为本拍归一化动作向量。奖励为 `0.1 + 0.6/(1+e²) + 0.3 exp(−0.08e) − 0.02 mean(a²)`，达标结束另加 2，物理越界扣 10。时限截止与越界分别向训练器报告。
- 每次训练步数是 128 的正整数倍。32768 步分成四段，每段 8192 步，从新回合开始。每段结束在全部 24 个开发样本上进行确定性验证。优先选择成功数最多的检查点，平局时取平均归一化误差较小者，再平局取较早者。每拍误差最大计 100，越界后剩余拍按 100 处理。
- 32768 步是首轮预算。报告需保留所有种子和失败记录，并区分样本效率、收敛表现和计算成本。

## 断点与复验

`.checkpoint` 保留网络、优化器、SAC 回放池、Python / NumPy / Torch 随机源状态和选模历史。每段开头按训练种子加已完成步数设置环境种子，恢复后采用相同顺序。断点包含序列化训练对象，仅供本机可信训练目录续跑。

JSON 的 `sha256` 覆盖任务、算法、种子、步数、所用版本、训练和开发工况摘要、选模历史、输入输出定义及权重。训练耗时 `training_seconds` 单独统计实际学习时间，排除选模与保存。测试 `tests/test_training_v2.py` 检查两种算法的导出动作和断点恢复，并验证文件损坏时会拒绝推理。
