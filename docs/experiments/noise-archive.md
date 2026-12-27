# 倒立摆带噪声实验归档

本页保留测量噪声、状态估计及推力修正的研究记录。代码、输入、冻结参数和评测入口
均沿用原路径。恢复其中一项时，先核对对应版本、工况、估计器和分母。
这些实验共享过固定的离散 LQR，但各批难度和样本数不同，不能跨批次直接排名。

当前三种控制方法直接使用无噪声测量。即使旧研究中有无噪声标称组，只要仍接入了
观测器，其反馈链路也与当前实验不同。新实验不读取旧策略的估计值或历史轨迹。

## 如何找到之前的方案

| 研究问题 | 保留的设计和复算说明 |
| --- | --- |
| 摆杆接近直立时为什么仍会超时 | [早期噪声复盘](noise-study.md)与[原始诊断](cartpole-diagnosis.md) |
| 怎样区分传感器误差和外力 | 原观测器、固定卡尔曼滤波 q22 与自适应滤波 a12，见下方四项实验 |
| 如何减小推力突变 | [推力修正 g13](jitter.md)、[叠加在 LQR 上的局部 MPC m33](cart-mpc.md) |
| 撤去外力后怎样回中 | [分阶段权重](cart-recovery.md)、[回中制动](cart-brake.md)、[首次恢复后的保持](cart-stability.md) |
| 怎样兼顾平稳和受扰时的估计 | [分阶段滤波](cart-phase-kf.md)、[受扰时调整预测方差](cart-gated-kf.md) |
| 取消 LQR 偏差限制是否更好 | [解除限制与独立线性 MPC](cart-free-mpc.md)，均使用 a12，独立方案为 h12 |

复算前在完整 Git 克隆中安装 `python -m pip install ".[dev,linear]"`。
下列命令从仓库根目录执行，输出目录须为新路径。带 `--holdout` 的旧工况只供复核，
不可回流开发选参。归档前的网页演示可从提交 `7f296d1` 的 `docs` 目录恢复，
当前五页演示只保留无噪声下的 PID、LQR 与独立 MPC。

## 固定 LQR，比较状态估计

[估计精度、闭环效果和车速超限原因](estimation.md)使用六类新开发工况。
三档纯噪声下，现有观测器通过 43/144，线性 KF 和 EKF 各通过 46/144。
摆杆测量噪声对真实车速影响明显，未知外力下现有方案恢复更好，默认观测器保持不变。

```shell
python -m harness.estimation_study --out runs/my-estimation
python -m harness.estimation_study --verify runs/my-estimation
```

### 卡尔曼滤波的 Q、R 整定

[九套候选与独立验证](kalman-qr.md)保持 LQR 8 不变。
新保留组中，调优 KF 比原 KF 多通过 10/768 例，成功率差的 95% 区间跨零。
脉冲后的恢复例数从 58/128 增至 74/128，纯噪声下角速度误差增加 4.38%。
现有观测器仍然保留。复算需包含预审提交的 Git 历史。

```shell
python -m harness.kalman_study --out runs/my-kf-dev --workers 4
python -m harness.kalman_study --holdout --out runs/my-kf-check --workers 4
python -m harness.kalman_study --holdout --verify runs/my-kf-check --workers 4
```

### 新息自适应卡尔曼滤波

[新息自适应与两条基线的对照](innovation.md)固定 LQR 8。
1,152 个新工况中，原观测器、固定 KF q22 和自适应 KF 分别通过 432、447、455 例。
自适应方案改善了两项摆杆估计精度，外力恢复从 q22 的 102/192 提至 126/192。
两者外力组最终均通过 44 例。总成功率差的区间跨零，保留现有默认方案。

```shell
python -m harness.innovation_study --out runs/my-innovation-dev --workers 4
python -m harness.innovation_study --holdout --out runs/my-innovation-check --workers 4
python -m harness.innovation_study --holdout --verify runs/my-innovation-check --workers 4
```

### 推力抖动与真实车速

[消噪对照和独立验证](jitter.md)保持 LQR 8 和 a12 不变。
在 1,536 个新工况上，增加推力修正 g13 后通过数从 548 提至 604，外力恢复从
165/256 提至 188/256。末段推力抖动降低 6.70%，闭环两项估计误差增加均低于 0.03%。
末段车速均方根增加 3.62%，位置超限增多，仍保留原默认方案。

```shell
python -m harness.jitter_probe --out runs/my-jitter-probe --workers 5
python -m harness.jitter_study --out runs/my-jitter-dev --workers 5
python -m harness.jitter_study --holdout --out runs/my-jitter-check --workers 5
python -m harness.jitter_study --holdout --verify runs/my-jitter-check --workers 5
```
