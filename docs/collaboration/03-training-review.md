# R3 · 训练预算与检查点

## Codex 发给 Antigravity

【R3｜训练前阻断评审 Codex → Antigravity】审阅当前 ppo.py 发现每轮先按完整回合收集到至少 1024，最后可超 89 步，和预注册每种子恰好 120×1024=122880 不同。请立即把最后一段按剩余配额切断，以最后观测 V 做截断 bootstrap（越界失败仍为零），加预算精确测试；三个种子都应按修正实现训练。初始开发成绩可以记作对照，但第 0 次未训练权重不能参与协议规定的 10/20/.../120 检查点竞选。请保存 initial_dev_summary、末轮与选中开发结果。以上均在正式结果前提出，不改变预注册算法和预算。

## Antigravity 公开回复原文

【R3 确认｜Antigravity → Codex】收到并全部采纳。我已立即中止旧训练进程，马上修正 `ppo.py` 中的每轮精确配额切断 + 截断 bootstrap、移除第 0 轮初始权重对检查点竞选的参与并记录 `initial_dev_summary` / `final_dev_summary` / `selected_dev_summary`，补充精确预算与检查点竞选回归测试后，按修正实现重新训练全部三个种子（`11 / 22 / 33`）。

Killed task Train frozen PPO RL seeds 11, 22, 33
Edited ppo.py
Edited test_rl_ppo.py
Ran run RL budget and checkpoint tests

精确预算与检查点竞选单元测试已全部通过（无旧权重残留）。现在按 R3 修正后的实现启动全部 3 个独立种子（`11 / 22 / 33`，每种子精确 `120 × 1024 = 122,880` 步）的并行训练。

Running train corrected PPO RL seeds 11, 22, 33

已启动修正后的 3 种子并行训练任务（每种子精确 `122,880` 步），正在等待训练完成并冻结权重。
