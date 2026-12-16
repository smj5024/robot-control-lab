# 实验执行与复核规范

从项目根目录运行以下命令。当前可运行的示例使用两个固定策略替身和一个标量计数器，专门覆盖控制器成功、失败和超时。真实倒立摆的模型、物理单位、阈值及恢复判据由[倒立摆基准](benchmarks/inverted_pendulum.md)单独确定。

## 本地验收

运行示例只需要 Python 3.10 或更高版本及其标准库。每次运行指定一个新的输出目录。旧目录由运行器保留。

```powershell
python -m harness demo --out runs/smoke-001
python -m harness verify runs/smoke-001
```

开发时在仓库根目录创建虚拟环境。Windows PowerShell 可以直接调用虚拟环境内的解释器。

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -e ".[dev]"
.\.venv\Scripts\python -m ruff check .
.\.venv\Scripts\python -m ruff format --check .
.\.venv\Scripts\python -m pytest
```

Linux 和 macOS 对应的解释器路径是 `.venv/bin/python`。工程配置集中在 `pyproject.toml`。CI 用同样三项检查验证 Python 3.10 和 3.14。公开接口带类型标注，工具版本随开发依赖固定。[Python 打包指南](https://packaging.python.org/en/latest/guides/writing-pyproject-toml/) · [Ruff 配置](https://docs.astral.sh/ruff/configuration/) · [pytest 项目实践](https://docs.pytest.org/en/stable/explanation/goodpractices.html)

## 接入一种控制方法和一个基准

| 组件 | 实现者负责的内容 | 由 harness 统一处理 |
| --- | --- | --- |
| 控制器 | 实现 `Policy.reset` 和 `act(observation)`，每回合重置自身状态。PID 固定增益，RL 固定权重、归一化统计及推理随机性 | 只给策略传白名单中的只读数值观测，记录请求动作 |
| 仿真和评分 | 实现 `Benchmark` 的重置、观测、快照、状态推进、终止与评分。显式声明 `dt`、标量动作上下限、观测字段及其单位 | 应用同一限幅，每步保存实际施加动作和推进后的状态，统一处理步数耗尽 |
| 工况与实验 | 用 `Case(scenario, seed, initial_state, inputs)` 冻结初态与逐步 `StepInput(disturbance, noise)`，为每个控制器快照提供创建新实例的工厂 | 每个已登记控制器运行每个工况一次。按工况名及评测种子配对，校验初态、控制周期、限幅和观测字段一致 |

可直接参照 [demo.py](demo.py) 组装 `Controller`、`Case` 并调用 [run_study](study.py)。工况生成器使用局部随机源，先生成完整外部输入序列。两种策略产生不同轨迹时，它们仍经历同一个预定扰动；策略内部的随机调用也不会改变另一端的外部输入。带随机推理的策略应在工厂中绑定可复现的推理设置，并纳入快照版本。

## 从开发进入正式比较

- **开发阶段**使用 `purpose="development"` 调参、选模型、调试指标。记录 PID 调参范围与预算、RL 训练步数与选择检查点的规则。训练种子标识独立训练过程，评测种子标识配对工况。
- **冻结设计**后使用 `purpose="comparison"`。协议记录 `id`、`revision`、`task`、`observation`、`action`、`termination`、`metrics`、`review`。在这些字段或扩展字段中写清单位、计分时段、初态及扰动分布、成功条件、源代码版本和依赖环境。版本引用应能找回对应的配置、权重和归一化参数。
- **预检**要求每个 RL 方法有多个互异训练种子，至少有一个传统基线。显式登记开发工况，程序拒绝与正式评测重复的“工况名、种子”组合。评审时还须核对来源相同的样本是否改了名字、模型训练是否接触测试工况、登记的版本与工厂实际加载的文件是否一致。
- **复跑**时从相同版本重建工厂，复用清单中的初态和输入序列，写入新目录。分别核验两次输出，再逐步比较轨迹和指标。确定性示例在同环境中检查逐字节一致；含数值积分或硬件差异的基准应在运行前写下各量容差。

## 如何计分和读取结果

`outcome()` 在初态及每次状态推进后执行。基准须显式判定成功，包括需要保持稳定到最后一个采样点的任务。耗尽输入且尚未达到终止条件记为超时。非法动作及控制器异常记为失败回合。动力学或评分程序异常会中止本次运行并保留已写入的记录。

| 指标 | 统计口径 |
| --- | --- |
| 稳定率 | 每个工况、每个控制器快照分别统计。成功数除以全部预登记回合数，失败和超时均进入分母。缺少任何一端的记录时拒绝生成完整汇总。 |
| 跟踪误差、控制开销 | 每个快照给出其成功回合的条件均值和有效样本数。比较两端时，仅在双方均成功且指标均有观测的同一配对工况计算差值。计算输入开销时采用实际施加的动作，并由基准预先规定积分时段。 |
| 恢复时间 | 报告实测恢复时间的均值及未观测数量。两端都有实测恢复的配对才计算差值。基准须区分无扰动工况和施加了扰动但未恢复的工况，单列未恢复或观察期结束的比例。 |

配对差的方向统一为 RL 减传统基线。报告保留各训练种子的结果、配对总数和四种成功组合。只在共同成功样本上有优势时，结论须写明这个条件。表中的点估计描述已跑工况；若要声称某方法具有普遍优势，应按训练种子和配对工况分别处理不确定性，并报告覆盖范围与区间。[Agarwal 等的强化学习评测研究](https://proceedings.neurips.cc/paper/2021/hash/f514cec81cb148559cf475e7426eed5e-Abstract.html)

## 产物与复核范围

| 输出 | 用途 |
| --- | --- |
| `manifest.json` | 保存运行用途、协议、Python 版本、平台、控制器版本和训练种子，以及逐个工况的初态和完整外部输入。 |
| `episodes.jsonl` | 每行一个回合，含终止原因、原始指标、白名单观测、噪声、扰动、请求和实际动作、逐步状态。 |
| `summary.json` | 给出各工况和控制器快照的分母、状态计数、指标覆盖及配对差。 |
| `checksums.json` | 所有产物写完后才生成。记录前三个文件的 SHA-256；中断的运行保留现场，重试使用新目录。 |

`verify` 核对文件摘要、配对完整性、逐步外部输入、动作限幅，并从已记录的回合指标重算汇总。物理模型与单回合指标的正确性由基准测试验证。接入倒立摆时，至少准备一个有解析预期的动力学样例、一条含上下限饱和的轨迹，以及刚好达到与少一个采样点的稳定时间窗样例。报告结论时引用协议版本、运行目录、有效样本数和失效工况。

## 倒立摆 servo-v1 的准入与复核

本节只适用于倒立摆多指标对照，沿用公共 Simulator。旧实验保持旧口径。
先锁定评分和工况，再调参，最后复验，保留组用过即归档，下一轮必须换组。

1. 只允许开发组整定。两种方法各 3 轮，每轮 3 个候选，另测原版。
   线性局部优化只产生参数。实际成绩用 64 个配对开发回合，未入选项要保留。
2. 每回合 90 拍。按稳定带归一四维真实误差，成功 25、跟踪 40、回中速度 15、
   用力 10、平稳 10。异常和越界 0 分，超时只失去成功和回中分。先比较失败数，
   再按平均分、成功数和候选顺序选优。阈值和具体公式见 docs/decisions/004-servo.md。
3. 冻结源码、权重、开发记录与评分。Antigravity 复核提交后登记到
   docs/tasks/servo.json 的 pre_review。正式入口检查提交、文件摘要和选优记录。
   分支和审核记录由维护者核实，脚本不能证明签名者身份。
4. 同组 96 工况比较 18 个配置。相同初态、扰动、噪声、观测器、限幅，不能用
   工况编号或剩余时间决策。分组计分，按镜像对整块抽样，给出配对分差和区间。
   逐个训练种子报告，另列共同成功指标、超时、越界与未恢复数量，不按成功率单独排名。

在安装 linear 可选依赖的源码目录复算。先用新路径验证开发组，再检查正式资料。
只有通过预审且具备 Git 历史时才能运行正式命令。同机相同 Python、NumPy、SciPy
版本复算会检查逐拍浮点数，跨平台重跑应保留新目录并解释数值差异。

```shell
python -m harness.servo_tune --out runs/new-tune.json
python -m harness.servo_tune --verify docs/results/servo-dev.json
python -m harness.servo_study --out runs/new-dev
python -m harness.servo_study --holdout --out runs/new-holdout
python -m harness.servo_study --verify runs/new-holdout
```
