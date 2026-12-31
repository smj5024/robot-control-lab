# Cubini 运动控制实验室

这里比较四种机器人的运动控制方法。想验证一个控制思路，可以先用经典控制建立
基线，再在相同的初态和外界输入下比较学习策略。每个回合都保存真实状态、
观测、目标和执行器动作，包含失败和超时。当前成果来自数学模型和物理仿真。

## 样机练习

[POWSOS 双轮平衡车](example/powsos_balance/README.md)从 STM32 主控诊断、
姿态测量和单轮台架点动开始。先备份固件，核对跳线、SWD 与电源。尚未上板验证。

## 倒立摆 · PID、LQR、独立 MPC

[五页交互演示](docs/lab.html)第 2 页可切换反馈环路。第 3 页在同一工况叠加三条轨迹。
点“噪声实验”，分别开启传感器、电机或两者，再点“放大末 2 秒”观察车速和推力。
切换“直接测量”“KF 15 Hz”“KF 75 Hz”可对比同一时刻的真值、测量和估计。
三种方法始终每秒控制 15 次。第 4 页显示 MPC 规划与实加力。
第 5 页“噪声对照”可切换反馈和超限项。手动调参只影响当前演示。

**网页教学对照**每组 64 例。关闭噪声时三者全部通过。两种噪声叠加时，
PID、LQR、MPC 直接测量分别通过 21、22、22 例，同频卡尔曼滤波后通过 31、35、25 例。
把传感器采样提高到每秒 75 次再滤波，分别通过 60、61、53 例。
增加采样需要更多独立读数。另两批新工况的结果、限制及复算见[状态估计实验](docs/experiments/cart-feedback.md)。
可用 `node tools/check_lab_noise.cjs docs/lab-sim.js --check docs/noise-results.js` 复算网页。

[固定 KF 75 Hz 复调 MPC](docs/experiments/mpc-kf75.md)使用独立的六组带噪仿真。
双噪声达标从 134/192 提到 148/192，末段实际推力差增加 3.80%。当前演示和 Python 默认都用分段调权 MPC。
所有工况保持同一套切换条件。参数滑块调近直立段，起步或强扰动时自动切换。

安装 `.[linear]` 后可直接使用控制器。下例在仓库中运行，使用当前默认反馈方案。

```python
from harness.cartpole_default import simulate
from harness.feedback_cases import NoiseCase
from robot_control_lab.impact_filter import ImpactKalman

case = NoiseCase(seed=42, angle_deg=12)
result, trace = simulate(case, estimator=ImpactKalman(case.scale))
print(result["status"], len(trace))
```

外部项目从 `robot_control_lab.cartpole_mpc` 导入 `CartpoleMPC`，每拍调用
`act(observation, (0.0, 0.0))` 得到请求力，再用 `applied(force)` 回读实际力。
以下 clean_study 入口只复算历史实验。

**无噪声基准**沿用选定的串级 PID 和离散 LQR。三种方法读取车位、车速、摆角和角速度，
共用非线性倒立摆模型与执行器。未知外力和参数偏差仍可存在。
在仓库根目录运行以下命令，分别使用新的输出目录。

```shell
python -m pip install ".[linear]"
python -m harness.clean_study --out runs/clean-dev
python -m harness.clean_study --validation --out runs/clean-validation
python -m tools.export_clean runs/clean-validation --out runs/rebuilt-results.js
```

[无噪声对照实验](docs/experiments/cart-clean.md)说明等价性检查、选参和全新工况复验。
开发组用于选参，复验组按冻结配置运行。[带噪声实验归档](docs/experiments/noise-archive.md)
保留状态估计、推力修正与旧预测控制的结果和复算方法。

## 看 Cubini 三维演示

用支持 WebGL 2 的浏览器打开 [官网](docs/index.html#promo-reels)。
三段演示均为 12 秒，可以断网播放。拖动环绕观察，Shift 加滚轮缩放，
双击复位。暂停后按逗号或句号前后移动 1/30 秒，或切换到等轴测、正视、侧视与俯视。

- 林道越野可在 3.4 秒查看腾空姿态，在 7 秒查看前屏与凸石的接触。
- 磁吸组装可从俯视检查三核串联，再切到侧视观察双涵道飞翼落位。
- 峡谷航拍可在跟随镜头中同时查看机头画面和轮足收放。

机身边长按 80 毫米设定。越野轮胎沿整个胎宽求支撑点，前屏和机壳按简化外形避让地形。
起跳、对接和航迹按演示时间编排。画面里的位姿和间隙仅用于说明设计，
不代表控制器的实验成绩或样机性能。渲染使用随站点提供的 Three.js 0.160.1，
[MIT 许可](docs/vendor/three.LICENSE.md)随库保留。

在仓库根目录用 Node.js 复核轮胎、前屏、模块间距、旋翼转速和回放一致性。
GitHub Actions 的 Cubini 3D motion 单独运行此项检查，Python 基础检查仍可脱离网页执行。

```shell
node tools/check_cubini_motion.cjs docs/cubini-motion.js
```

## 历史倒立摆基线 · servo-v1（包含测量噪声）

PID 与 LQR 各用 9 个新设计，在开发组选择后冻结。新 96 个工况上两者各通过
77 例，校准 PPO、SAC 与变增益反馈各通过 78 例。传统方案回中更快，综合分更高。
[五项评分和完整对照](docs/experiments/servo.md)包含误差、用力、恢复时间及配对区间。
[调参过程](docs/experiments/servo-dev.md)保留所有设计、增益和 Q、R 的取法。
在源码目录安装 `linear` 扩展，执行下面的命令复核 1,280 个调参回合并运行开发组对照。
正式组复算要求见[实验规则](harness/PROTOCOL.md)。

```shell
python -m harness.servo_tune --replay
python -m harness.servo_study --out runs/my-servo-dev
```

## 倒立摆专项（上一版）

用统一估计器比较 PID、LQR、原始网络、校准后的 PPO 和 SAC。
既有四模型基准继续用 compare，专项使用独立入口，不覆盖原归档。
下面先跑开发组，输出目录需使用新名字。

```shell
python -m robot_control_lab.precision_study --out runs/precision-dev
python -m robot_control_lab.precision_study --verify runs/precision-dev
```

[专项对照和限制](docs/experiments/precision.md)记录 48 个留出工况和复验命令。
将生成的 `episodes.jsonl` 加载到双策略回放即可查看轨迹。
使用公共仿真器时按下例连接控制器与观测器，只需要 Python 标准库。

```python
from robot_control_lab import Simulator, build_cases
from robot_control_lab.observer import CartObserver
from robot_control_lab.precision import controller

case = build_cases("cartpole", "dev")[0]
sim = Simulator(case, estimator=CartObserver())
actor = controller("ppo", 33)
actor.reset()
state, target = sim.reset()
while not sim.done:
    result = sim.step(actor.act(state, target))
    state, target = result.observation, result.target
print(result.success)
```

## 先跑一个实验

Python 3.10 起可用。核心包不需要第三方库。矩阵算法和完整对照用 linear 扩展。
在本仓库根目录安装，命令的输出目录要使用新名字。

```shell
python -m pip install ".[linear]"
python -m robot_control_lab demo --task rover --out runs/my-rover
python -m robot_control_lab verify runs/my-rover
```

用浏览器打开[双策略回放](docs/trace-v2.html)，选择输出目录中的
`episodes.jsonl`。暂停后拖动时间滑块，查看同一时刻两条轨迹的位置和动作。
提前终止的一侧保持在自己的末帧。网页只读取本地文件。

| 任务名 | 控制目标和动作 | 经典基线 |
| --- | --- | --- |
| motor | 转速跟踪，电枢电压 | PI、LQI |
| rover | 移动目标跟拍，左右轮角速度 | 纯追踪、位姿反馈 |
| rotor | 平面悬停和移动，左右旋翼推力 | 串级 PID、LQR |
| cartpole | 摆杆直立、小车回中，水平推力 | 串级 PID、LQR |

每个任务另有 PPO、SAC 各三个训练种子。统一按四组工况进行比较。
阅读[模型和物理量](docs/model-design.md)可核对坐标正方向、稳定范围和偏差。
[倒立摆噪声复盘](docs/experiments/noise-study.md)解释了杆竖直时小车为何还会超时。

## 简化轮足底盘

[第一阶段开发实验](docs/experiments/wheel-leg.md)将腿长锁定，双轮同速直立。
先装 linear 扩展，再运行以下命令。回放文件仍为 `episodes.jsonl`。
这组数据独立于上面四个模型的正式成绩。

```shell
python -m robot_control_lab.wheel_leg --out runs/my-wheel
python -m robot_control_lab.wheel_leg --verify runs/my-wheel
```

## 从其他项目调用

安装 wheel 后，在自己的程序里创建控制器。每个回合开始先重置。
下面的控制器每 10 毫秒接收一次电机转速和电流，返回电压请求。
执行器按实际量程限幅，控制器内部同时防止积分继续累积。

```python
from robot_control_lab.models import make_controller

controller = make_controller("motor", "pi", {"kp": 0.36, "ki": 3.0})
controller.reset()
(voltage,) = controller.act((25.0, 0.8), (30.0,))
```

也可直接导入 PID、LQR、LQI、卡尔曼滤波等组件。所有向量以元组传递，
按模型声明的 states、targets、actions 依次排列，量纲与限幅见每个 Channel。
同一对象各通道使用该模型的 dt，单位为秒。模拟器先测量，再估计、控制、限幅和
延迟，最后叠加外扰并推进。卡尔曼预测使用上一次实际施加的动作。

## 训练和试验

```shell
python -m robot_control_lab compare --out runs/my-benchmark
python -m robot_control_lab verify runs/my-benchmark
python -m robot_control_lab.tuning --task rover --method pose --request "跟拍平稳一些" --out runs/tune.json
python -m robot_control_lab.tuning --restore runs/tune.json --out runs/original.json
```

[四模型基准中的倒立摆实测](docs/experiments/balance-v23.md)中，PPO 通过 42/72，SAC 通过 51/72。
两者采用 LQR 初值，带噪组仍全部超时。其余三个模型沿用原权重。
只跑倒立摆可给 compare 加 `--task cartpole`，新旧策略同场复验用 `--holdout`。
原版全量复现用 `--legacy`。verify 自动识别归档版本。

```python
from robot_control_lab.balance import load_balance

# 观测依次为位置、速度、杆角与角速度，目标为位置与杆角。角度用弧度。
policy = load_balance("sac", 11)
(force,) = policy.act((0.0, 0.0, 0.1, 0.0), (0.0, 0.0))
```

[历史四模型对照结果](docs/experiments/benchmark-v2.md)已逐拍复算 768 条记录。调参只在开发集尝试，
最多三轮、每轮三个候选。默认参数需要单独审核才能更改。
[中文调参实例](docs/tuning.md)包含平稳和精度的取舍。
复训时另装 train 扩展，按[训练与断点说明](docs/training-v2.md)操作。

## 多形态仿真原型

安装 simulation 扩展后，自建差速车可直接运行。下面的命令收集 MuJoCo
轨迹，训练轮式预测模型，选择反馈增益，再回到物理仿真验证四条留出路线。

```shell
python -m pip install ".[simulation]"
python -m robot_control_lab.world_model --out runs/my-world.json
```

[多形态试验](docs/mujoco-lab.md)覆盖轮式跟拍、四旋翼、四足和双足，
包含开源模型版本、许可证与下载步骤。[轮式预测试验](docs/world-model.md)
给出多步误差、用过的样本和物理复验结果。全部属于仿真原型。

## 倒立摆旧版与教学演示

用 Node.js 对照仿真、交互参数和页面跳转。第 3 页可通过
`?policy=pid#slide-3`、`?policy=lqr#slide-3` 或 `?policy=mpc#slide-3` 直接选择方法。

```shell
node tools/check_lab_sim.cjs docs/lab-sim.js docs/lab-art.js
node tools/check_lab_ui.cjs docs/lab.html docs/lab-sim.js docs/lab-art.js docs/clean-results.js docs/lab.js
```

以下入口保留旧版四组教学工况、120 个历史回合和回放脚本。
历史教学 PPO 与新版使用不同的奖励、观测和预算，结果分开报告。

### 常用入口

| 想做什么 | 入口 |
| --- | --- |
| 看 Cubini 的设计构想，动手调试倒立摆 | [Cubini 首页](docs/index.html) · [倒立摆交互实验室](docs/lab.html) |
| 看懂一拍内从观测到推力，再到下一拍反馈的过程 | [控制闭环总图（可放大）](docs/control-loop.svg) · [项目架构与三种控制策略](docs/architecture.md) |
| 理解 PPO 怎么学、学好后怎样给小车施力 | [PPO 的训练和控制](controllers/rl/README.md#ppo-如何学会施力) |
| 看公式、增益和小车为何要先反向推动 | [串级 PID 设计](controllers/traditional/README.md) |
| 调初态和 LQR 的 Q、R，观察动画 | [离线参数实验](examples/lqr-lab.html) |
| 在同一时间轴上检查真实轨迹 | [回放使用说明](replay/README.md) |
| 查正式工况、奖励、训练预算和选模规则 | [冻结协议](docs/experiment-protocol.md) |
| 看 24 工况正式对照结论、图表与详细数据 | [正式对照结果](docs/experiments/benchmark-v1.md) |
| 重跑评测、审计和训练 | [复现步骤](docs/reproduce.md) |
| 参与开发、接手任务或复核实验 | [开发规范](AGENTS.md) · [当前进展](PROJECT_STATUS.md) |

### 教学基准

从静止的 5°、15°、30°、45° 右倾出发，PID 与 LQR 都在前两组成功，30° 超时，45° 在 0.729333 秒同时越界。45° 时两者的请求力不同，连续 11 拍施加的力都被限在 +10 N，于是产生了同一条实际轨迹。这套基准用于检查历史实现和动画的兼容性。

### 历史正式对照

四类工况分别考察小角度、较大倾角、近直立观测噪声与外力脉冲。每类 6 个配对样本，两个传统控制器与 3 个 PPO 冻结快照各自独立运行；完整批次共 120 个回合。发布前还会独立复算记录并核对模型来源，详见[正式对照结果](docs/experiments/benchmark-v1.md)。

## 开发与验证

Python 3.10 及以上版本可用于仿真。开发依赖与检查规则在 [pyproject.toml](pyproject.toml)，agent 的分工与提交边界在 [AGENTS.md](AGENTS.md)。
