# 交接状态

当前主线 main 已合入 0.2.0 第一阶段、灵伴官网及第二阶段物理/世界模型原型。
先运行 `python -m harness.governance resume` 查看当前分支、实际提交和任务。
检查 `git status --short --branch` 与任务中列出的测试，再继续下一步。

后续开发固定使用唯一开发分支 `codex/dev`：每次完成一项新功能并推送复验后，必须等产品负责人确认并合入 `main` 后才能继续下一项，禁止新建多个分支或未合并连续抢跑。
训练中断时使用同一配置和目录加 `--resume`，评测复跑使用新目录。

## 倒立摆整定和评分

任务 docs/tasks/servo.json，协议 004，入口 python -m harness.servo_study。
开发记录 docs/results/servo-dev.json 已复算。PID 2、LQR 8 各通过 53/64。
正式组在 d62cf91 预审通过后完成并逐拍复算 1728 个回合。结论和限制见 docs/results/servo.md，独立复验进度见任务记录。保留组已使用，禁止据此回调参数。

## 倒立摆同观测对照

本轮只改倒立摆。位置、速度、角度和角速度共用标称预测与卡尔曼校正，
校准由既有六份冻结网络直立点斜率决定，未重新训练权重。任务记录
docs/tasks/precision.json，逐种子复验见 docs/results/precision.md。
后续若改参数或观测器，单独预先登记新保留工况。

## 倒立摆训练修复

见 docs/tasks/balance.json。旧权重和评分均保留，单独登记 lab-v2.3 的
四维奖励、策略初值与选模规则。Antigravity 已复验 bc8e146 的 768 和 336 个回合。
PPO 42/72、SAC 51/72，带噪组仍全超时。结果和限制见 docs/results/balance-v23.md。
简化轮足模型属于第一阶段，关节和轮地接触细化留在第二阶段。

## 锁腿轮足开发验证

上项已在 999e5d1 合入。当前任务见 docs/tasks/wheel-leg.json，模型说明和
全部开发结果见 docs/results/wheel-leg.md。共 312 回合，逐拍复算一致。
只对比直接迁移与固定缩放，无轮足专训。下一步先复核本项开发结果和合并状态，
后续另登记带噪估计对照与独立留出工况。

## 当前审核状态

第一阶段 e6cc533、官网 0e175c3 与第二阶段开发原型 9a4f0a4 均已通过独立复验并合入 main。
独立审核结论和检查范围见 docs/tasks/review-2026-12-13.md。
后续新功能统一推送到固定分支 `codex/dev` 串行候审，经产品负责人确认合并入 `main` 后再开启下一轮。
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
预审中的工况混杂、上次动作缺失、配平与类型问题已修正，全部已并入 main 并清理多余功能分支。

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
