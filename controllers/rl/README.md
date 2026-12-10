# 强化学习方法（PPO-Clip MLP · `ppo-mlp-v1`）

本目录管理倒立摆直立平衡基准的纯 Python、零外部依赖连续动作 PPO-Clip 强化学习策略、物理奖励函数、独立种子训练入口与冻结权重加载校验。模块导入时不启动训练、不写文件。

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
