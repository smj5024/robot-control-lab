# Robot Control Lab

**同一台仿真小车、同一批初态和外部输入，PID、LQR 与独立训练的强化学习策略分别能做到什么？** 首个基准是小车倒立摆的直立平衡。运行器统一限幅、推进动力学、判断终止并计算指标。所有失败与超时都保留。

## 从哪里开始

| 想做什么 | 入口 |
| --- | --- |
| 用交互幻灯片看倒立摆建模、LQR 调参到 RL 演进 | [控制原理与 RL 演进幻灯片](docs/index.html)（支持 GitHub Pages 静态发布） |
| 看懂一拍内从观测到推力，再到下一拍反馈的过程 | [控制闭环总图（可放大）](docs/control-loop.svg) · [项目架构与三种控制策略](docs/architecture.md) |
| 理解 PPO 怎么学、学好后怎样给小车施力 | [PPO 的训练和控制](controllers/rl/README.md#ppo-如何学会施力) |
| 看公式、增益和小车为何要先反向推动 | [串级 PID 设计](controllers/traditional/README.md) |
| 调初态和 LQR 的 Q、R，观察动画 | [离线参数实验](examples/lqr-lab.html) |
| 在同一时间轴上检查真实轨迹 | [回放使用说明](replay/README.md) |
| 查正式工况、奖励、训练预算和选模规则 | [冻结协议](docs/experiment-protocol.md) |
| 看 24 工况正式对照结论、图表与详细数据 | [正式对照结果](docs/results/benchmark-v1.md) |
| 重跑评测、审计和训练 | [复现步骤](docs/reproduce.md) |
| 看 Codex 和 Antigravity 如何对齐、返工与验收 | [协作记录](docs/collaboration/README.md) |

## 教学基准

从静止的 5°、15°、30°、45° 右倾出发，PID 与 LQR 都在前两组成功，30° 超时，45° 在 0.729333 秒同时越界。45° 时两者的请求力不同，连续 11 拍施加的力都被限在 +10 N，于是产生了同一条实际轨迹。这套基准用于检查历史实现和动画的兼容性。

## 正式对照

四类工况分别考察小角度、较大倾角、近直立观测噪声与外力脉冲。每类 6 个配对样本，两个传统控制器与 3 个 PPO 冻结快照各自独立运行；完整批次共 120 个回合。发布前还会独立复算记录并核对模型来源，详见[正式对照结果](docs/results/benchmark-v1.md)。

## 开发与验证

Python 3.10 及以上版本可用于仿真。开发依赖与检查规则在 [pyproject.toml](pyproject.toml)，agent 的分工与提交边界在 [AGENTS.md](AGENTS.md)。
