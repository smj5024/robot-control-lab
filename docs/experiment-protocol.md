<a name="cart-pole-upright-balance-benchmark-protocol-benchmark-v1"></a>

# 小车倒立摆直立平衡实验协议（`benchmark-v1`）

> **冻结时间**　在强化学习训练和正式对照评测开始之前。
>
> **适用范围**　在非线性仿真中，让已经接近直立的摆杆保持平衡。本协议不含从下垂位置把杆摆起的任务。
>
> **实验约定**　评测分布、扰动和噪声序列、奖励函数、强化学习网络、训练预算与检查点选择规则均提前固定。看到正式结果后不得再调整超参数、奖励或权重。强化学习能否超过 PID 或 LQR，由实验结果决定。

[查看这一版本的英文原文](https://github.com/smj5024/robot-control-lab/blob/cbb5004cc465050f2ad0147b522554fea4beb6d5/docs/experiment-protocol.md)

<a name="1-protocol-identity--compatibility"></a>

## 1. 协议标识与教学版本兼容性

| 项目 | 冻结值 |
| --- | --- |
| 协议标识 | `cartpole-upright-comparison` |
| 协议版本 | `benchmark-v1` |
| 控制目标 | 在执行器限幅、传感器噪声和外力脉冲条件下，让摆杆保持直立（`theta = 0 rad`），同时让小车回到 `x = 0 m`。 |
| 教学版本 | 回归测试覆盖原教学命令 `python -m harness cartpole-lqr`、`python -m harness cartpole-pid-lqr` 和默认的 `CartPole()`（`allow_disturbance=False`），确保原有行为兼容。 |
| 复核依据 | 在种子 `11 / 22 / 33` 开始训练、正式运行 `run_study(purpose="comparison")` 之前，协议已冻结在 `docs/experiment-protocol.md`。Codex 以架构师身份独立复核。 |

<a name="2-plant-dynamics-disturbance-injection-termination--metrics"></a>

## 2. 动力学、外力扰动、终止条件与指标

`LQR`、`PID` 和所有强化学习种子的策略使用同一个非线性刚体倒立摆模型 `CartPole(allow_disturbance=True)`。

- **物理参数**　小车质量 `M = 1.0 kg`，均匀摆杆质量 `m = 0.1 kg`，半杆长 `l = 0.5 m`（全长 `1.0 m`），摆杆绕支点的转动惯量 `I = 4 m l^2 / 3`，重力加速度 `g = 9.8 m/s^2`。
- **状态与观测**　`(x, v, theta, omega)` 依次为小车位置、车速、摆杆角度和角速度，单位为 `(m, m/s, rad, rad/s)`。正 `x` 和正推力向右，正 `theta` 表示摆杆从直立位置顺时针向右倾斜。
- **控制与积分频率**　控制频率为 `15 Hz`（`dt = 1/15 s`）。动力学积分频率为 `750 Hz`，每个控制周期包含 `50` 个四阶龙格–库塔（RK4）子步，`physics_dt = 1/750 s`。每回合上限为 `6.0 s`，对应 `90` 次控制更新、`4500` 个物理子步。
- **电机限幅与外力的施加顺序**
  1. 策略读取 `s_obs = s_true + noise`。加性观测噪声只进入策略输入，动力学与评分使用真实状态。
  2. 运行器将策略请求的电机力限幅，得到 `applied_action = clip(requested_action, -10.0, +10.0) N`。
  3. 物理积分时在限幅后的电机力上叠加水平脉冲力 `F_dist`，单位为 `N`，向右为正。作用在小车上的合力为 `F_total = applied_action + F_dist`。
- **终止与成功判定**
  - 任一物理子步首次出现 `|x| > 2.4 m`（`cart_out_of_bounds`）或 `|theta| > pi/2 rad`（`pole_out_of_bounds`）时，立即判该回合失败。
  - 进入四维稳定带须同时满足 `|x| <= 0.02 m`、`|v| <= 0.05 m/s`、`|theta| <= 1 deg` 和 `|omega| <= 5 deg/s`。
  - 成功（`stable_at_horizon`）要求运行满 `4500` 个物理子步（`6.0 s`），且结束前至少连续 `375` 个物理子步（`0.5 s`）都在稳定带内。
  - 到 `6.0 s` 时若末段尚未连续驻留 `375` 个子步，则记录为超时 `timeout`，原因为 `step_limit`。
- **评价指标**
  - `stability_rate` 为该类工况的成功回合数除以全部登记回合数，分母包含失败和超时。
  - `tracking_error` 是所有已完成物理子步上杆角相对直立位置的均方根误差，单位为 `rad`。汇总只取成功回合，两种控制器的配对差值只取双方均成功的同一工况。
  - `control_effort` 是在已完成物理子步上对实际电机力的平方作时间积分 `integral(applied_action^2 dt)`，单位为 `N^2·s`。外部扰动力 `F_dist` 不计入电机开销。
  - `recovery_time` 只对实际出现非零外力（`F_dist != 0`）的回合定义。脉冲结束时（`t_pulse_end`）从 `0` 开始统计在四维稳定带内连续驻留的物理子步。首次连续达到 `375` 步的时刻为确认恢复时刻，按 `recovery_time = t_confirm - t_pulse_end` 记录恢复时间，单位为秒。
  - `summary.json` 启用 `report_recovery_events = true`。每个 `(scenario, controller_id)` 的 `recovery_events` 分列无扰动的回合数 `no_event`、有扰动的回合数 `disturbed_episodes`、已恢复数 `recovered`、未恢复数 `unrecovered`，以及未恢复率 `unrecovered_rate = unrecovered / disturbed_episodes`。若 `disturbed_episodes == 0`，未恢复率记为 `null`。

<a name="3-frozen-formal-evaluation-suite-24-paired-cases"></a>

## 3. 正式评测的 24 个配对工况

四类工况分别使用 6 个评测种子（`1001..1006`），共 **24 个配对工况**，每个控制器都运行同一批。每类都保持左右各半，3 个奇数种子 `1001, 1003, 1005` 对应向右或正向，3 个偶数种子 `1002, 1004, 1006` 对应向左或负向。同一类中还会改变初态或扰动幅值。

<a name="31-small-tilt-small-initial-angle-no-noise-no-disturbance"></a>

### 3.1 `small-tilt` 小初始倾角，无噪声、无扰动
初态为 `(0.0, 0.0, radians(theta_deg), 0.0)`。

| 评测种子 | 初始倾角 `theta_deg` |
| --- | --- |
| `1001` | `+4.0°` |
| `1002` | `-4.0°` |
| `1003` | `+7.0°` |
| `1004` | `-7.0°` |
| `1005` | `+10.0°` |
| `1006` | `-10.0°` |

<a name="32-large-tilt-larger-initial-angle-no-noise-no-disturbance"></a>

### 3.2 `large-tilt` 较大初始倾角，无噪声、无扰动
初态为 `(0.0, 0.0, radians(theta_deg), 0.0)`。

| 评测种子 | 初始倾角 `theta_deg` |
| --- | --- |
| `1001` | `+16.0°` |
| `1002` | `-16.0°` |
| `1003` | `+20.0°` |
| `1004` | `-20.0°` |
| `1005` | `+24.0°` |
| `1006` | `-24.0°` |

<a name="33-noisy-upright-near-upright-with-additive-observation-noise-no-disturbance"></a>

### 3.3 `noisy-upright` 直立附近，加观测噪声，无外力扰动
针对全部 90 个控制周期，使用局部随机数生成器 `random.Random(seed)` 预先生成四维零均值加性高斯噪声。同一工况下，每种控制器接收完全相同的噪声序列。各分量的基础标准差如下。
- `sigma_x = 0.004 m`
- `sigma_v = 0.015 m/s`
- `sigma_theta = radians(0.35)` (`0.35°`)
- `sigma_omega = radians(1.5)` (`1.5°/s`)

| 评测种子 | 初态 `(x_m, v_m_s, theta_deg, omega_deg_s)` | 噪声倍率 |
| --- | --- | --- |
| `1001` | `(+0.04, 0.0, +2.0°, 0.0)` | `0.75x` |
| `1002` | `(-0.04, 0.0, -2.0°, 0.0)` | `0.75x` |
| `1003` | `(-0.06, 0.0, +3.5°, 0.0)` | `1.00x` |
| `1004` | `(+0.06, 0.0, -3.5°, 0.0)` | `1.00x` |
| `1005` | `(+0.08, 0.0, +5.0°, 0.0)` | `1.25x` |
| `1006` | `(-0.08, 0.0, -5.0°, 0.0)` | `1.25x` |

<a name="34-impulse-disturbance-upright-rest-with-3-step-external-force-pulse-from-t--20-s-no-noise"></a>

### 3.4 `impulse-disturbance` 从直立静止开始，在 `t = 2.0 s` 时施加持续 3 个控制周期的外力脉冲，无噪声
初态为 `(0.0, 0.0, 0.0, 0.0)`。在控制步 `30, 31, 32` 对小车施加水平外力 `(F_dist,)`，即 `t in [2.0 s, 2.2 s]`，持续 `0.2 s`，`t_pulse_end = 2.2 s`。其余 87 个控制步的 `disturbance = ()`。

| 评测种子 | 脉冲力 `F_dist`（`step = 30, 31, 32`） | 冲量（`N·s`） |
| --- | --- | --- |
| `1001` | `+3.0 N` | `+0.60` |
| `1002` | `-3.0 N` | `-0.60` |
| `1003` | `+4.5 N` | `+0.90` |
| `1004` | `-4.5 N` | `-0.90` |
| `1005` | `+6.0 N` | `+1.20` |
| `1006` | `-6.0 N` | `-1.20` |

<a name="4-training--development--evaluation-isolation"></a>

## 4. 训练、开发验证与正式评测的隔离

<a name="41-isolated-development-validation-cases-development_cases-16-cases"></a>

### 4.1 供检查点选择的 16 个独立开发工况（`development_cases`）
训练期间只用这组工况选择检查点。正式评测通过 `run_study(purpose="comparison", development_cases=...)` 显式登记开发集，检查它与 24 个正式工况没有重合。

- `dev-small-tilt`（`seeds 201..204`）的初始杆角依次为 `theta = +5.5°, -5.5°, +8.5°, -8.5°`。
- `dev-large-tilt`（`seeds 201..204`）的初始杆角依次为 `theta = +14.0°, -14.0°, +19.0°, -19.0°`。
- `dev-noisy-upright`（`seeds 201..204`）的两组初态分别为 `(±0.05 m, 0, ±2.5°, 0)` 和 `(∓0.07 m, 0, ±4.0°, 0)`。由局部 `random.Random(seed)` 生成高斯观测噪声，两组分别乘以 `0.85x` 和 `1.15x`。
- `dev-impulse-disturbance`（`seeds 201..204`）从直立静止开始，在 `step = 30, 31, 32` 施加持续 3 个控制周期的脉冲，幅值依次为 `+3.5 N, -3.5 N, +5.25 N, -5.25 N`。

<a name="42-online-rl-training-sampling-distribution"></a>

### 4.2 在线强化学习的训练采样分布
用当前训练种子专属的 `random.Random(training_seed)` 为每条训练轨迹独立抽取初态，并按相应类别抽取噪声或扰动。训练采样与正式评测种子 `1001..1006` 以及正式评测工况隔离。下文 `U(a, b)` 表示区间上的均匀分布。

- **小到中等倾角，占 30%**。`x ~ U(-0.25, 0.25) m`，`v ~ U(-0.25, 0.25) m/s`，`theta ~ U(-14°, +14°)`，`omega ~ U(-25°/s, +25°/s)`。无噪声、无扰动。
- **较大倾角，占 25%**。`x ~ U(-0.15, 0.15) m`，`v ~ U(-0.15, 0.15) m/s`，`|theta| ~ U(12°, 25°)`，从 `{-1, +1}` 随机取符号，`omega ~ U(-15°/s, +15°/s)`。无噪声、无扰动。
- **带噪声的近直立状态，占 25%**。`x ~ U(-0.15, 0.15) m`，`v ~ U(-0.10, 0.10) m/s`，`theta ~ U(-8°, +8°)`，`omega ~ U(-15°/s, +15°/s)`。加性高斯观测噪声的倍率取自 `U(0.5, 1.5)`。
- **随机外力脉冲，占 20%**。`x ~ U(-0.08, 0.08) m`，`v ~ U(-0.08, 0.08) m/s`，`theta ~ U(-4°, +4°)`，`omega ~ U(-10°/s, +10°/s)`。单个脉冲从 `step ~ randint(15, 45)` 开始，持续 `randint(2, 4)` 个控制周期，幅值 `|F_dist| ~ U(2.0, 6.5) N`，方向随机。

<a name="5-frozen-rl-algorithm-reward-function--training-budget"></a>

## 5. 强化学习算法、奖励函数与训练预算

<a name="51-independence-guarantee-no-imitation-or-traditional-initialization"></a>

### 5.1 策略的独立初始化与训练
- 策略权重只由训练种子的随机数生成器初始化。隐藏层采用 Xavier 均匀初始化，输出层在以零为中心的窄区间 `[-0.05, +0.05]` 上均匀采样，偏置全为零。
- 初始化、奖励和优化均不使用 PID 或 LQR 增益、示范轨迹或行为克隆项。

<a name="52-algorithm--architecture-ppo-mlp-v1"></a>

### 5.2 算法与网络结构（`ppo-mlp-v1`）
- **算法**采用纯 Python 实现的连续动作 PPO-Clip。策略网络（Actor）选择推力，价值网络（Critic）估计状态价值。训练采用广义优势估计（GAE），在时间截断处用末状态价值自举估计。在每轮训练中打乱小批次，使用 Adam 优化，并按全局 L2 范数裁剪梯度。
- **观测归一化**使用固定尺度 `scale = (1.0 m, 1.5 m/s, 0.5 rad, 1.5 rad/s)`，按分量计算 `s_norm = clip(s_obs / scale, -5.0, 5.0)`。
- **策略网络**是多层感知机，结构为 `4 -> 16 (tanh) -> 16 (tanh) -> 1 (linear normalized force mean mu)`。四维输入经过两层各含 16 个单元的隐藏层，线性输出归一化推力的均值。
  - 训练时采样 `u ~ Normal(mu, sigma^2)`，请求电机力 `F_req = 10.0 * u`，由环境限制到 `[-10.0, +10.0] N`。
  - 探索强度由标准差 `sigma` 控制，从第 `0` 轮的 `0.45`（相当于 `4.5 N`）线性降到最后一轮的 `0.06`（`0.6 N`）。
  - 冻结评测时直接使用确定性均值 `F_req = 10.0 * mu`。策略没有回合内记忆状态，评测中不更新权重。
- **价值网络**也是多层感知机，结构为 `4 -> 16 (tanh) -> 16 (tanh) -> 1 (linear state value V(s))`，线性输出该状态的价值估计。

<a name="53-per-step-dense-physical-reward-function"></a>

### 5.3 每个控制步的物理奖励
在每个控制步 `t` 结束时，用此时的真实状态 `(x, v, theta, omega)` 计算奖励。公式中的各项依次衡量总体状态偏差、靠近目标的精度、是否进入四维稳定带、电机用力以及越界失败。

```text
p_coarse   = 0.35 * (x / 1.0)^2 + 0.08 * (v / 1.5)^2
           + 1.20 * (theta / 0.5)^2 + 0.12 * (omega / 1.5)^2
r_precise  = 0.80 * exp(-((x / 0.08)^2 + (v / 0.20)^2 + (theta / 0.05)^2 + (omega / 0.25)^2))
r_band     = 0.50 if in_4d_stable_band else 0.0
p_action   = 0.03 * (applied_action / 10.0)^2 + 0.005 * (requested_action / 10.0)^2
p_terminal = 15.0 if failed_out_of_bounds else 0.0

reward_t   = 1.0 + r_precise + r_band - p_coarse - p_action - p_terminal
```

<a name="54-training-budget--checkpoint-selection"></a>

### 5.4 训练预算与检查点选择
- **训练种子**为 `11`、`22`、`33`。各自独立在 CPU 上运行，给定种子的训练过程是确定的。
- **每个种子的预算**为 `120` 轮 PPO 更新，每轮 `1,024` 个控制步，总计恰好 `122,880` 步。轨迹用完当轮剩余额度时，在配额边界截断该段，并用价值网络对末次观测的估计 `V(s)` 自举。因真实越界而终止的轨迹，其末状态的自举值取零。
- **PPO 超参数**为 `gamma = 0.99`、`gae_lambda = 0.95`、`clip_eps = 0.20`、`ppo_epochs = 4`、`minibatch_size = 128` 和 `max_grad_norm = 0.5`。策略网络学习率 `adam_lr_actor = 3e-3 -> 3e-4` 与价值网络学习率 `adam_lr_critic = 5e-3 -> 5e-4` 均线性衰减。
- **选模规则**在第 `0` 轮先对随机初始化、尚未训练的策略运行一次 16 个独立 `development_cases`，把结果存为 `initial_dev_summary`，仅作初始参照。候选检查点来自第 `10, 20, ..., 120` 轮，每次都在相同的 16 个 `development_cases` 上评估确定性策略。第 `120` 轮的结果单独记为 `final_dev_summary`。在候选中先按开发成功数、再按开发平均回报取最大值，即最大化 `(dev_success_count, dev_mean_return)`，冻结所选策略，并将其开发结果记为 `selected_dev_summary`。
- **权重存储与完整性校验**将冻结权重保存为 `controllers/rl/weights/ppo_cartpole_v1_seed{11,22,33}.json`。每个文件用 `weights_sha256` 校验权重，并用 `inference_sha256` 校验完整推理配置，包括 `method`、`protocol_revision`、`revision`、`training_seed`、`action_scale_n`、`observation_normalization.{fields,scale,clip}` 和 `actor`。评测通过 `load_verified_policy_snapshot` 将每个快照读入内存并校验一次，将 `file_sha256`、`inference_sha256` 和 `weights_sha256` 写入 `manifest.json`，随后从该内存快照创建独立的策略实例。

<a name="6-registered-controllers-for-formal-comparison"></a>

## 6. 正式评测登记的控制器

| 控制器标识 | 类别 | 方法 | 版本 | 训练种子 |
| --- | --- | --- | --- | --- |
| `lqr` | `traditional` | `lqr` | `lesson-v1` | `null` |
| `pid` | `traditional` | `pid` | `cascade-v1` | `null` |
| `ppo-seed11` | `rl` | `ppo-mlp-v1` | `ppo-mlp-v1-seed11` | `11` |
| `ppo-seed22` | `rl` | `ppo-mlp-v1` | `ppo-mlp-v1-seed22` | `22` |
| `ppo-seed33` | `rl` | `ppo-mlp-v1` | `ppo-mlp-v1-seed33` | `33` |

<a name="7-reproducible-commands"></a>

## 7. 复现命令

```powershell
# 重新训练一个种子（同时指定三个种子可使用 --seeds 11 22 33）
python -m controllers.rl train --seed 11 --out controllers/rl/weights/ppo_cartpole_v1_seed11.json

# 运行冻结的 24 个正式工况，校验产物的哈希和重算结果
python -m harness cartpole-comparison --out runs/cartpole-comparison-v1
python -m harness verify runs/cartpole-comparison-v1

# 重放两个原有教学实验
python -m harness cartpole-lqr --out runs/legacy-lqr
python -m harness cartpole-pid-lqr --out runs/legacy-pid-lqr

# 启动轨迹回放界面，可读取教学 PID/LQR 和正式对照的 JSONL 文件。按实际位置替换下面的本机路径。
python -m replay --episodes D:\workroom\robot_control_lab\runs\cartpole-pid-lqr-20261129\episodes.jsonl
```
