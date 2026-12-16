# 倒立摆直立平衡评测结果

协议 `cartpole-upright-comparison`，版本 `benchmark-v1`。本次运行覆盖 4 类工况、24 个配对初态及外部输入序列，5 个控制器快照各完成一遍，共 120 回合。

## 总览

lqr 成功 11/24，pid 成功 15/24，ppo-mlp-v1 的独立训练结果为11 种子 18/24、22 种子 17/24、33 种子 18/24。结果仅描述这批仿真工况与冻结策略。各训练种子使用同一批评测条件，传统基线在每个条件只运行一次。

下表按工况比较成功数。RL 一列给出各独立训练种子的最小值与最大值，同一行的分母均为该工况实际预登记的初态数。

| 工况 | 每种快照的分母 | lqr 成功数 | pid 成功数 | RL 方法 | 训练种子数 | RL 成功数范围 |
| --- | --- | --- | --- | --- | --- | --- |
| small-tilt | 6 | 6 | 6 | ppo-mlp-v1 | 3 | 6 |
| large-tilt | 6 | 4 | 2 | ppo-mlp-v1 | 3 | 5–6 |
| noisy-upright | 6 | 1 | 1 | ppo-mlp-v1 | 3 | 0 |
| impulse-disturbance | 6 | 0 | 6 | ppo-mlp-v1 | 3 | 6 |

## 稳定性

成功率的分母包括超时与失败。总体行按预登记的全部工况计算。

| 工况 | 快照 | 训练种子 | 回合数 | 成功 | 失败 | 超时 | 成功率 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 全部 | lqr | — | 24 | 11 | 0 | 13 | 45.8% |
| 全部 | pid | — | 24 | 15 | 0 | 9 | 62.5% |
| 全部 | ppo-seed11 | 11 | 24 | 18 | 0 | 6 | 75.0% |
| 全部 | ppo-seed22 | 22 | 24 | 17 | 1 | 6 | 70.8% |
| 全部 | ppo-seed33 | 33 | 24 | 18 | 0 | 6 | 75.0% |
| small-tilt | lqr | — | 6 | 6 | 0 | 0 | 100.0% |
| small-tilt | pid | — | 6 | 6 | 0 | 0 | 100.0% |
| small-tilt | ppo-seed11 | 11 | 6 | 6 | 0 | 0 | 100.0% |
| small-tilt | ppo-seed22 | 22 | 6 | 6 | 0 | 0 | 100.0% |
| small-tilt | ppo-seed33 | 33 | 6 | 6 | 0 | 0 | 100.0% |
| large-tilt | lqr | — | 6 | 4 | 0 | 2 | 66.7% |
| large-tilt | pid | — | 6 | 2 | 0 | 4 | 33.3% |
| large-tilt | ppo-seed11 | 11 | 6 | 6 | 0 | 0 | 100.0% |
| large-tilt | ppo-seed22 | 22 | 6 | 5 | 1 | 0 | 83.3% |
| large-tilt | ppo-seed33 | 33 | 6 | 6 | 0 | 0 | 100.0% |
| noisy-upright | lqr | — | 6 | 1 | 0 | 5 | 16.7% |
| noisy-upright | pid | — | 6 | 1 | 0 | 5 | 16.7% |
| noisy-upright | ppo-seed11 | 11 | 6 | 0 | 0 | 6 | 0.0% |
| noisy-upright | ppo-seed22 | 22 | 6 | 0 | 0 | 6 | 0.0% |
| noisy-upright | ppo-seed33 | 33 | 6 | 0 | 0 | 6 | 0.0% |
| impulse-disturbance | lqr | — | 6 | 0 | 0 | 6 | 0.0% |
| impulse-disturbance | pid | — | 6 | 6 | 0 | 0 | 100.0% |
| impulse-disturbance | ppo-seed11 | 11 | 6 | 6 | 0 | 0 | 100.0% |
| impulse-disturbance | ppo-seed22 | 22 | 6 | 6 | 0 | 0 | 100.0% |
| impulse-disturbance | ppo-seed33 | 33 | 6 | 6 | 0 | 0 | 100.0% |

## 同工况配对比较

每行按同一工况和同一评测种子配对。差值取候选减基线，再在有效配对上求均值。角度指标是回合内的角度均方根误差（RMSE），推力开销是实际电机力的平方时间积分。两项指标仅比较双方都成功的回合，括号内为有效配对数。负值表示候选的误差或开销较小。

| 工况 | 候选 | 训练种子 | 基线 | 配对数 | 都成功 | 仅候选成功 | 仅基线成功 | 都未成功 | ΔRMSE ° (n) | Δ开销 N²·s (n) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 全部 | ppo-seed11 | 11 | lqr | 24 | 10 | 8 | 1 | 5 | -0.0954 (10) | +8.2251 (10) |
| 全部 | ppo-seed22 | 22 | lqr | 24 | 10 | 7 | 1 | 6 | +0.2987 (10) | +6.3242 (10) |
| 全部 | ppo-seed33 | 33 | lqr | 24 | 10 | 8 | 1 | 5 | -0.0513 (10) | +9.4368 (10) |
| 全部 | ppo-seed11 | 11 | pid | 24 | 14 | 4 | 1 | 5 | -1.1255 (14) | -6.7227 (14) |
| 全部 | ppo-seed22 | 22 | pid | 24 | 14 | 3 | 1 | 6 | -0.9387 (14) | -7.7604 (14) |
| 全部 | ppo-seed33 | 33 | pid | 24 | 14 | 4 | 1 | 5 | -1.0975 (14) | -6.0063 (14) |
| 全部 | pid | — | lqr | 24 | 9 | 6 | 2 | 7 | +0.4384 (9) | +9.5276 (9) |
| small-tilt | ppo-seed11 | 11 | lqr | 6 | 6 | 0 | 0 | 0 | -0.2551 (6) | +4.7853 (6) |
| small-tilt | ppo-seed22 | 22 | lqr | 6 | 6 | 0 | 0 | 0 | -0.0959 (6) | +3.7590 (6) |
| small-tilt | ppo-seed33 | 33 | lqr | 6 | 6 | 0 | 0 | 0 | -0.2424 (6) | +5.6014 (6) |
| small-tilt | ppo-seed11 | 11 | pid | 6 | 6 | 0 | 0 | 0 | -0.6654 (6) | -1.7195 (6) |
| small-tilt | ppo-seed22 | 22 | pid | 6 | 6 | 0 | 0 | 0 | -0.5063 (6) | -2.7458 (6) |
| small-tilt | ppo-seed33 | 33 | pid | 6 | 6 | 0 | 0 | 0 | -0.6528 (6) | -0.9034 (6) |
| small-tilt | pid | — | lqr | 6 | 6 | 0 | 0 | 0 | +0.4103 (6) | +6.5048 (6) |
| large-tilt | ppo-seed11 | 11 | lqr | 6 | 4 | 2 | 0 | 0 | +0.1441 (4) | +13.3848 (4) |
| large-tilt | ppo-seed22 | 22 | lqr | 6 | 4 | 1 | 0 | 1 | +0.8905 (4) | +10.1721 (4) |
| large-tilt | ppo-seed33 | 33 | lqr | 6 | 4 | 2 | 0 | 0 | +0.2354 (4) | +15.1899 (4) |
| large-tilt | ppo-seed11 | 11 | pid | 6 | 2 | 4 | 0 | 0 | -0.7075 (2) | -12.1208 (2) |
| large-tilt | ppo-seed22 | 22 | pid | 6 | 2 | 3 | 0 | 1 | -0.1452 (2) | -15.4668 (2) |
| large-tilt | ppo-seed33 | 33 | pid | 6 | 2 | 4 | 0 | 0 | -0.6291 (2) | -10.5851 (2) |
| large-tilt | pid | — | lqr | 6 | 2 | 0 | 2 | 2 | +0.6814 (2) | +22.8575 (2) |
| noisy-upright | ppo-seed11 | 11 | lqr | 6 | 0 | 0 | 1 | 5 | — (0) | — (0) |
| noisy-upright | ppo-seed22 | 22 | lqr | 6 | 0 | 0 | 1 | 5 | — (0) | — (0) |
| noisy-upright | ppo-seed33 | 33 | lqr | 6 | 0 | 0 | 1 | 5 | — (0) | — (0) |
| noisy-upright | ppo-seed11 | 11 | pid | 6 | 0 | 0 | 1 | 5 | — (0) | — (0) |
| noisy-upright | ppo-seed22 | 22 | pid | 6 | 0 | 0 | 1 | 5 | — (0) | — (0) |
| noisy-upright | ppo-seed33 | 33 | pid | 6 | 0 | 0 | 1 | 5 | — (0) | — (0) |
| noisy-upright | pid | — | lqr | 6 | 1 | 0 | 0 | 5 | +0.1207 (1) | +1.0041 (1) |
| impulse-disturbance | ppo-seed11 | 11 | lqr | 6 | 0 | 6 | 0 | 0 | — (0) | — (0) |
| impulse-disturbance | ppo-seed22 | 22 | lqr | 6 | 0 | 6 | 0 | 0 | — (0) | — (0) |
| impulse-disturbance | ppo-seed33 | 33 | lqr | 6 | 0 | 6 | 0 | 0 | — (0) | — (0) |
| impulse-disturbance | ppo-seed11 | 11 | pid | 6 | 6 | 0 | 0 | 0 | -1.7249 (6) | -9.9266 (6) |
| impulse-disturbance | ppo-seed22 | 22 | pid | 6 | 6 | 0 | 0 | 0 | -1.6356 (6) | -10.2062 (6) |
| impulse-disturbance | ppo-seed33 | 33 | pid | 6 | 6 | 0 | 0 | 0 | -1.6984 (6) | -9.5830 (6) |
| impulse-disturbance | pid | — | lqr | 6 | 0 | 6 | 0 | 0 | — (0) | — (0) |

## 外力扰动与恢复

发力前已结束的回合单列。“未恢复”只计实际受扰且截至真实终止时刻仍无确认恢复的回合。平均时间仅在有实测恢复的样本上计算。

| 工况 | 快照 | 全部 | 无事件 | 施扰前结束 | 实际受扰 | 确认恢复 | 受扰未恢复 | 平均恢复 s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| small-tilt | lqr | 6 | 6 | 0 | 0 | 0 | 0 | — |
| small-tilt | pid | 6 | 6 | 0 | 0 | 0 | 0 | — |
| small-tilt | ppo-seed11 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| small-tilt | ppo-seed22 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| small-tilt | ppo-seed33 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| large-tilt | lqr | 6 | 6 | 0 | 0 | 0 | 0 | — |
| large-tilt | pid | 6 | 6 | 0 | 0 | 0 | 0 | — |
| large-tilt | ppo-seed11 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| large-tilt | ppo-seed22 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| large-tilt | ppo-seed33 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| noisy-upright | lqr | 6 | 6 | 0 | 0 | 0 | 0 | — |
| noisy-upright | pid | 6 | 6 | 0 | 0 | 0 | 0 | — |
| noisy-upright | ppo-seed11 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| noisy-upright | ppo-seed22 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| noisy-upright | ppo-seed33 | 6 | 6 | 0 | 0 | 0 | 0 | — |
| impulse-disturbance | lqr | 6 | 0 | 0 | 6 | 0 | 6 | — |
| impulse-disturbance | pid | 6 | 0 | 0 | 6 | 6 | 0 | 3.1373 |
| impulse-disturbance | ppo-seed11 | 6 | 0 | 0 | 6 | 6 | 0 | 2.4049 |
| impulse-disturbance | ppo-seed22 | 6 | 0 | 0 | 6 | 6 | 0 | 1.9282 |
| impulse-disturbance | ppo-seed33 | 6 | 0 | 0 | 6 | 6 | 0 | 2.2556 |

恢复时间的配对差按同一场景与评测种子计算。双方均记录到恢复时间即纳入，覆盖情况见“双方确认恢复”列。

| 工况 | 候选 | 训练种子 | 基线 | 预设脉冲对数 | 双方确认恢复 | 平均恢复时间差 s |
| --- | --- | --- | --- | --- | --- | --- |
| impulse-disturbance | ppo-seed11 | 11 | lqr | 6 | 0 | — |
| impulse-disturbance | ppo-seed22 | 22 | lqr | 6 | 0 | — |
| impulse-disturbance | ppo-seed33 | 33 | lqr | 6 | 0 | — |
| impulse-disturbance | ppo-seed11 | 11 | pid | 6 | 6 | -0.7324 |
| impulse-disturbance | ppo-seed22 | 22 | pid | 6 | 6 | -1.2091 |
| impulse-disturbance | ppo-seed33 | 33 | pid | 6 | 6 | -0.8818 |
| impulse-disturbance | pid | — | lqr | 6 | 0 | — |

## 数据与复核

下表为当时的文件指纹。按[复现步骤](../reproduce.md)在本地生成三个文件，执行 `python -m harness verify <运行目录>` 校验配对批次和本次运行的文件完整性。

| 文件 | SHA-256 |
| --- | --- |
| manifest.json | `858699a1d24f1a96305e36f3cfae0a675676ca21b99c0c77634f22f7d0bf47b7` |
| episodes.jsonl | `8c7435f20603d6090249ff49d08dd6087af33b4b6b49289e47d7ef79fffd3ef3` |
| summary.json | `d18d218329e0fc8462d6c6a6c5e4ae948e9f1597486077847f443e47548363d7` |
