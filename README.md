# Cubini 运动控制实验室

这里比较四种机器人的运动控制方法。想验证一个控制思路，可以先用经典控制建立
基线，再在相同的初态和外界输入下比较学习策略。每个回合都保存真实状态、
观测、目标和执行器动作，包含失败和超时。当前成果来自数学模型和物理仿真。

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

## 倒立摆强基线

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

## 固定 LQR，比较状态估计

[估计精度、闭环效果和车速超限原因](docs/experiments/estimation.md)使用六类新开发工况。
三档纯噪声下，现有观测器通过 43/144，线性 KF 和 EKF 各通过 46/144。
摆杆测量噪声对真实车速影响明显，未知外力下现有方案恢复更好，默认观测器保持不变。

```shell
python -m harness.estimation_study --out runs/my-estimation
python -m harness.estimation_study --verify runs/my-estimation
```

### 卡尔曼滤波的 Q、R 整定

[九套候选与独立验证](docs/experiments/kalman-qr.md)保持 LQR 8 不变。
新保留组中，调优 KF 比原 KF 多通过 10/768 例，成功率差的 95% 区间跨零。
脉冲后的恢复例数从 58/128 增至 74/128，纯噪声下角速度误差增加 4.38%。
现有观测器仍然保留。复算需包含预审提交的 Git 历史。

```shell
python -m harness.kalman_study --out runs/my-kf-dev --workers 4
python -m harness.kalman_study --holdout --out runs/my-kf-check --workers 4
python -m harness.kalman_study --holdout --verify runs/my-kf-check --workers 4
```

### 新息自适应卡尔曼滤波

[新息自适应与两条基线的对照](docs/experiments/innovation.md)固定 LQR 8。
1,152 个新工况中，原观测器、固定 KF q22 和自适应 KF 分别通过 432、447、455 例。
自适应方案改善了两项摆杆估计精度，外力恢复从 q22 的 102/192 提至 126/192。
两者外力组最终均通过 44 例。总成功率差的区间跨零，保留现有默认方案。

```shell
python -m harness.innovation_study --out runs/my-innovation-dev --workers 4
python -m harness.innovation_study --holdout --out runs/my-innovation-check --workers 4
python -m harness.innovation_study --holdout --verify runs/my-innovation-check --workers 4
```

### 推力抖动与真实车速

[消噪对照和独立验证](docs/experiments/jitter.md)保持 LQR 8 和 a12 不变。
在 1,536 个新工况上，增加推力修正 g13 后通过数从 548 提至 604，外力恢复从
165/256 提至 188/256。末段推力抖动降低 6.70%，闭环两项估计误差增加均低于 0.03%。
末段车速均方根增加 3.62%，位置超限增多，仍保留原默认方案。

```shell
python -m harness.jitter_probe --out runs/my-jitter-probe --workers 5
python -m harness.jitter_study --out runs/my-jitter-dev --workers 5
python -m harness.jitter_study --holdout --out runs/my-jitter-check --workers 5
python -m harness.jitter_study --holdout --verify runs/my-jitter-check --workers 5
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

浏览器打开 [五页演示](docs/lab.html)，可离线翻页。第 2 页介绍串级 PID、离散 LQR、LQG 及其扩展等控制结构。
第 3 页对 PID 2 和 LQR 8 各保留唯一默认参数，支持滑块和数值实时调参与重置；另提供“LQG 与扩展”模式
（`?policy=lqg#slide-3` 直达固定 KF 标准 LQG 示例 `q22`，`?policy=guard#slide-3` 默认同噪对比 `a12 + g13`、
`a12` 与 `q22`），可切换噪声、2 秒脉冲与“末 2 秒”视角。第 5 页默认展示 PPO/SAC 训练曲线及 96 例基线成绩，
可切换查看 1,536 例独立抗扰对照（原观测器单列，不与 96 例混算）。

- 用 Node.js 将仿真逐拍对照 Python，并检查动画中的车位、摆角与推力修正指示。运行
  `node tools/check_lab_sim.cjs docs/lab-sim.js docs/lab-art.js`，
  界面措辞、参数精简与 URL 路由复核运行
  `node tools/check_lab_ui.cjs docs/lab.html docs/lab-sim.js docs/lab-art.js docs/lab-learning.js docs/lab.js`。
- 安装 train 依赖后运行 `python -B tools/check_lab_learning.py`。按训练种子
  11、22、33 各复跑 32,768 步，核对开发集成绩和入选网络，输出每段平均损失。
  每个检查点的达标数合计三次训练各 24 例。复算不会覆盖权重。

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
