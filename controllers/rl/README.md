# 强化学习方法（PPO-Clip MLP · `ppo-mlp-v1`）

本目录管理倒立摆直立平衡基准的纯 Python、零外部依赖连续动作 PPO-Clip 强化学习策略、物理奖励函数、独立种子训练入口与冻结权重加载校验。模块导入时不启动训练、不写文件。

## PPO 如何学会施力

训练时，让小车在仿真里反复尝试。策略网络（Actor）接收车位、车速、摆角、角速度，给出一个平均动作。训练器围绕这个动作采样，让小车探索不同推力；电机按 ±10 N 的限制执行。根据随后的小车和摆杆状态、用力大小与越界情况，训练器算出奖励。价值网络（Critic）估计从当前观测出发能得到多少未来回报。PPO 用一段轨迹估计这次选择比预期好多少，据此提高或降低相似动作的概率。更新目标中的概率比裁剪限制了单批样本鼓励策略变化的幅度。开发集用于从训练过程里选出一份权重。

正式控制时只加载选好的 Actor。每隔 1/15 秒，先按固定尺度归一化四项观测，再通过两层各 16 个单元的网络，将输出均值乘以 10 N 作为请求力。电机限幅后推进仿真，下一拍重新观测。同一份冻结策略收到相同的四个数，会给出同一个请求力。训练用的 Critic、奖励和探索采样都在训练阶段发挥作用。

例如小车在中央静止、摆杆向右倾 5°、角速度为零时，种子 11 的冻结策略第一拍请求向右约 8.01 N。同一状态下，默认 LQR 请求约 3.47 N，串级 PID 在刚复位时请求约 3.87 N。正推力让小车先向右追上正在倾倒的杆；下一拍的力取决于更新后的状态。这个例子只比较第一拍。[查看反馈路径](../../docs/control-loop.svg) · [项目架构](../../docs/architecture.md)

## 模块与文件

- `reward.py`：纯物理稠密奖励（仅基于状态误差、四维稳定带、电机力正则与越界惩罚，不含 PID/LQR 信号）。
- `policy.py`：2 层 `tanh` MLP（`4 -> 16 -> 16 -> 1`）前向/解析反向传播、Adam 优化器、`MLPPolicy` 确定性推理接口，以及绑定整份推理配置（`method` / `protocol_revision` / `revision` / `training_seed` / `action_scale_n` / `observation_normalization.{fields,scale,clip}` / `actor`）的 `inference_sha256` + `file_sha256` 单次读取校验快照 `VerifiedPolicySnapshot`。
- `ppo.py`：CPU 确定性 PPO-Clip 训练器（精确每轮 `1024` 步配额截断与 bootstrap、GAE、隔离 16 工况开发集检查点竞选，排除第 0 轮初始权重）。
- `weights/ppo_cartpole_v1_seed{11,22,33}.json`：3 个独立训练种子的冻结权重与训练元数据。

## 可复现命令

```powershell
# 按单种子训练（或 --seeds 11 22 33 --workers 3 并行训练三个独立种子）
python -m controllers.rl train --seed 11 --out controllers/rl/weights/ppo_cartpole_v1_seed11.json
python -m controllers.rl train --seeds 11 22 33 --workers 3

# 运行冻结的 24 工况正式对比评测并执行 verify 校验
python -m controllers.rl evaluate --out runs/cartpole-comparison-v1
# 或直接通过 harness 入口运行
python -m harness cartpole-comparison --out runs/cartpole-comparison-v1
python -m harness verify runs/cartpole-comparison-v1
```

完整协议与分布冻结见 [docs/experiment-protocol.md](../../docs/experiment-protocol.md)。
