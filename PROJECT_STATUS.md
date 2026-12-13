# 交接状态

当前开发版本为 0.2.0 候选，起点 ca8845c。主线合并由项目负责人确认。
先运行 `python -m harness.governance resume` 查看当前分支、实际提交和任务。
检查 `git status --short --branch` 与任务中列出的测试，再继续下一步。

开发分支依赖顺序为工程规范、公共接口、算法、模型、训练、调参、验证。
官网从相同基线独立开发。保留全部未合并的功能分支。
训练中断时使用同一配置和目录加 `--resume`，评测复跑使用新目录。

## 当前审核状态

第一阶段 e6cc533，官网 0e175c3，第二阶段开发原型 9a4f0a4。
独立审核结论和检查范围见 docs/tasks/review-2026-12-13.md。
记录分支只保存审核和任务状态，不改实验。等产品负责人确认后才合并。
若代码发生变化，应针对实际新提交重新复验，不能沿用本轮通过结论。

## 第一阶段候选

从 7ab4af5 可恢复已经冻结的四个模型、24 个策略和公开包。
评测已完成，核对报告见 docs/results/benchmark-v2.md。新机器在仓库根目录
执行 README 的 compare 和 verify 命令。本机已有 runs/benchmark-v22-1213，
直接 verify 即可。切勿将只完成部分训练的 train-v21-1213 当作当前断点。
训练运行目录为 runs/train-v22-1213，种子 11、22、33，各 32768 步。
代码完整性检查使用 docs/decisions/weights-v2.2.json 的文件清单。
如果修改物理过程、工况或指标，请先说明变化、更新协议并独立复验。

恢复演练中，未继承开发会话的接手人依靠任务和 Git 找到了分工与下一步，
并指出最初的检查版本落后。已补充按提交登记的实际检查命令。
独立审核由 Antigravity 在原项目会话进行。M6 官网 5d487e3 已通过，
预审中的工况混杂、上次动作缺失、配平与类型问题已修正。
代码分支目前为草稿，未作合并或打标签。官网 PR #2 可独立复核。

小 Z 指 ChatGPT 私聊中的 Dot。已验证桌面会话收发，手机送达未确认。
额度阈值按账号、重置窗口和百分比去重，需要手动启动的会话提供最新读数。
不在仓库保存私人会话，不启用登录自启动，不开启按量补充额度。

## 第二阶段原型

在第一阶段候选提交 565835d 上增加两个独立模块。物理验证为 62f7bec，
轮式预测实验与该模块共用自建底盘。控制器版本由 Git 追踪，保留集见
docs/world-model.md。正式验收前仍须扩充地形、时长与随机种子。
本机的外部模型资源位于 runs/mujoco-sources-v1，供复验使用。
在 PowerShell 设置下列环境变量，避免跳过依赖真实模型的测试。

```powershell
$env:RCL_MUJOCO_MODELS = (Resolve-Path runs/mujoco-sources-v1).Path
python -m pytest -q
python -m harness.governance check
python -m robot_control_lab.world_model --out runs/next-world.json
```

Windows 上已完成轮式预测、选参和独立物理复验。DreamerRover 只验证了接口。
使用上游 DreamerV3 需要另行准备隔离环境，未启用 WSL 或云端计费。
