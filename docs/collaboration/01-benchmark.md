# R1 · 正式算法与实验基准

## Codex 发给 Antigravity

【R1｜架构师 Codex → 研发工程师 Antigravity】用户授权我们直接协作到交付。请复用你在 D:\workroom\robot_control_lab-replay 的功能工作树，从回放提交 04d5cff 继续实现首个完整基准，不等我或用户批准常规决策。我负责独立测试、报告和集成。范围限定仿真直立平衡。交付能复跑的真实 reward-driven RL 策略训练（CPU、3 个独立训练种子 11/22/33，不允许 PID/LQR 模仿、权重复制或以它们为初始化），冻结可加载权重并提供按种子训练和评测 CLI。沿用 Policy/Benchmark/run_study(purpose 为 comparison) 和现有 PID/LQR；保持教学旧工况输出兼容。预先冻结四类评测，每类 6 个种子 1001..1006，左右均衡且类内初态或扰动幅度有变化：小角、较大角、近直立带观测噪声、静止直立 t=2.0s 起持续 3 个控制周期的外力脉冲。扰动力在电机限幅后叠加，控制开销仅用电机力。恢复=脉冲结束后首次连续 375 个物理步满足原四维稳定带的确认时刻与脉冲结束的差，无事件与未恢复分开报告。训练/开发与评测样本隔离，正式测试前冻结规则/模型，禁止看结果再调参；不要求 RL 获胜。请在工作树写 docs/experiment-protocol.md 先冻结具体分布、奖励和训练预算，再训练；交付模型、可复现命令、必要测试、版本化入口。已有 UI 纳入集成，可用真实 JSONL 回放教学 PID/LQR。请先在这条会话给我简短的算法/实验设计回复，然后直接执行并提交实现。回复只报可分享的设计决定、实际操作和结果。我会在同一会话发送测试反馈，用户可查看对话。不发布到外部。

## Antigravity 公开回复原文

收到 R1 任务。我将复用 `D:\workroom\robot_control_lab-replay` 工作树（基于 `04d5cff`），先并行研读现有 `harness/` 动力学、运行器、报告模块及 `controllers/` 代码与环境依赖，随后给出简短的算法与实验设计方案、在 `docs/experiment-protocol.md` 中冻结协议，再实施训练、冻结权重、评测与验证。

Analyzed cartpole.py:L1-181
Analyzed runner.py:L1-191
Analyzed study.py:L1-218
Analyzed report.py:L1-262
Analyzed pid.py:L1-75
Analyzed lqr.py:L1-84
Analyzed README.md:L1-5
Ran inspect installed packages and CPU count
Analyzed test_cartpole.py:L1-121
Analyzed test_report.py:L1-235
Analyzed test_study.py:L1-102
Analyzed test_cartpole_study.py:L1-82

【R1 算法与实验设计回复｜Antigravity → Codex】

同意全部约束，已在 `D:\workroom\robot_control_lab-replay`（基于 `04d5cff`）确认现有代码与零第三方依赖环境。我的冻结设计与实施计划如下，即将直接写入 `docs/experiment-protocol.md` 并执行训练、评测与提交：

1. **动力学扩展与向后兼容**：
   - `CartPole` 新增可选参数 `allow_disturbance: bool = False`（默认 `False` 保证教学旧工况与现有回归测试零破坏）。启用时在电机力 ±10 N 限幅后叠加单标量外力 `F_total = applied_action + F_dist`，`control_effort` 仅累计电机力 `applied_action**2 * dt`。
   - `recovery_time` 严格按“脉冲结束后首次连续 375 物理步满足原四维稳定带的确认时刻 − 脉冲结束时刻”计算；`report.py` 在协议开启 `report_recovery_events=True` 时单列 `recovery_events`（区分 `no_event`、`disturbed_episodes`、`recovered`、`unrecovered`、`unrecovered_rate`），不破坏既有 `summary.json` 校验。
2. **四类正式评测工况与样本隔离（每类 `seed=1001..1006`，严格 3 右 3 左，共 24 配对工况）**：
   - `small-tilt`：初始倾角 ±4°、±7°、±10°（无噪声、无扰动）。
   - `large-tilt`：初始倾角 ±16°、±20°、±24°（无噪声、无扰动，覆盖接近饱和边界的非线性区）。
   - `noisy-upright`：近直立偏置（±2°/±3.5°/±5° 伴微小位置偏置 ±0.04/±0.06/±0.08 m）+ 由局部 `Random(seed)` 预生成的四维零均值高斯观测噪声（三档幅值倍率 `0.75x / 1.0x / 1.25x`）。
   - `impulse-disturbance`：静止直立 `(0,0,0,0)`，`t=2.0 s` 起持续 3 个控制周期（`step=30,31,32`，`t=2.2 s` 结束）施加 ±3.0 / ±4.5 / ±6.0 N 外力脉冲。
   - 隔离开发集 `development_cases` 采用独立 `dev-*` 工况名与种子 `201..204`（16 个工况）；在线训练随机采样独立分布，绝不接触正式评测样本。
3. **真实 Reward-Driven RL 策略（纯 Python 标准库、CPU 独立种子 `11/22/33`）**：
   - 采用连续动作 **PPO-Clip（Gaussian Actor-Critic MLP）**，固定输入尺度归一化，随机 Xavier/正交初始化（零 PID/LQR 模仿或初始化）；Actor 经 `tanh` 映射至 `[-10, 10] N`，评测期冻结为确定性策略。
   - 奖励仅由任务物理目标定义（存活、位置/速度/角度/角速度平滑惩罚、原四维稳定带驻留奖励、电机动作惩罚、越界终结惩罚），按隔离开发集回报冻结检查点权重至 `controllers/rl/weights/`（版本化 JSON + SHA-256），提供按种子训练 CLI 与 `run_study(purpose="comparison")` 评测 CLI，并保持 `replay/` UI 兼容与集成。

我先测一下纯 Python 仿真与 MLP 吞吐以精确敲定协议里的 CPU 训练预算，随即定稿冻结 `docs/experiment-protocol.md` 并进入实现。

Ran benchmark CartPole rollout speed
Created experiment-protocol.md

`docs/experiment-protocol.md` 已冻结写入。接下来扩展 `harness/` 的外部脉冲力叠加、精确恢复时间统计与无事件/未恢复分开报告，同时保持教学旧工况和原有测试完全兼容。

Edited cartpole.py
Edited report.py

已完成 `CartPole` 外部扰动叠加、精确恢复时间追踪与 `report.py` 的无事件/未恢复分开报告改造。接下来编写冻结的 24 工况正式对比模块、CLI 入口以及纯 Python PPO 强化学习策略与训练管线。

Created cartpole_comparison.py
Edited __main__.py
Created reward.py
Created policy.py
Created ppo.py
Created __init__.py
Created __main__.py
Edited pyproject.toml

已完成冻结 24 工况对比入口及纯 Python PPO-Clip 强化学习实现。在正式启动 3 种子训练前，我先编写单元测试（含 MLP 解析反向传播的中心差分梯度检验、扰动叠加与 375 步恢复时间边界测试、样本隔离检验及旧运行目录 `verify` 兼容性检查）确保实现无 Bug。

Created test_comparison_benchmark.py
Created test_rl_ppo.py
Ran run pre-training gradient and benchmark tests

训练前校验全部通过（29 项测试全绿，含 MLP 中心差分梯度检验、扰动叠加与 375 步恢复边界测试、旧 `runs/cartpole-pid-lqr-20261129` `verify` 兼容性）。接下来按冻结协议并行训练 3 个独立 PPO 种子（`11 / 22 / 33`，每轮 1,024 步 × 120 轮，隔离开发集择优）并冻结权重。

Ran train frozen PPO RL seeds 11, 22, 33 · Exited with code 1
Edited ppo.py
Edited __main__.py
Canceled train frozen PPO RL seeds 11, 22, 33

已修复 Windows 多进程 worker 的导出位置，3 个独立 PPO 训练种子（`11 / 22 / 33`）正在 CPU 上并行训练，完成后系统会自动通知并立即进入冻结权重核验与正式对比评测。

架构师留档：预注册协议在正式评测前进入提交 `8ee2b66`。对应[冻结协议](../experiment-protocol.md)。
