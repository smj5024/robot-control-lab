# 在本机复现实验

从仓库根目录运行下面的 PowerShell 命令。第一次使用先执行 `python -m venv .venv`，再执行
`.\.venv\Scripts\python.exe -m pip install -e ".[dev]"`。Linux 和 macOS 的解释器路径为 `.venv/bin/python`。
原始输出写入 Git 忽略的 `runs/`，每次复跑请换用新目录。

这里复现教学版倒立摆的 120 个回合。其他实验请按版本选择，避免混用不同参数和评分。
运行下表中的实验建议在安装时选用 `.[dev,linear]`。

| 版本 | 目标 | 复验说明 |
| --- | --- | --- |
| lab-v2.2 | 复跑原始四模型的 768 个回合 | [历史对照](experiments/benchmark-v2.md) |
| lab-v2.3 | 对照倒立摆修复前后的策略 | [原组与留出组](experiments/balance-v23.md) |
| precision-v1 | 比较统一估计器下的 15 个控制器 | [专项对照](experiments/precision.md) |
| servo-v1 | 复核 PID、LQR 参数和五项评分 | [开发组整定](experiments/servo-dev.md) · [正式对照](experiments/servo.md) |

## 用发布的冻结策略评测和回放

```powershell
$py = ".\.venv\Scripts\python.exe"
& $py -m harness cartpole-comparison --out runs/reproduce-01
& $py -m harness verify runs/reproduce-01
& $py tools/audit_frozen_design.py runs/reproduce-01 --out runs/reproduce-01/design-audit.json
& $py tools/audit_cartpole.py runs/reproduce-01 --out runs/reproduce-01/physics-audit.json
& $py tools/report_cartpole.py runs/reproduce-01 --out runs/reproduce-01/report.md
& $py -m replay --episodes runs/reproduce-01/episodes.jsonl
```

`manifest.json` 记录实验设计和每个控制器版本，`episodes.jsonl` 保存每个控制周期的输入、状态和动作，`summary.json` 保存评价结果。`verify` 校验文件与配对，两个独立审计程序分别检查冻结工况及逐物理步结果。

## 从随机初始化重新训练

```powershell
& $py -m controllers.rl train --seeds 11 22 33 --workers 3 --weights-dir runs/retrained-01
& $py -m harness cartpole-comparison --weights-dir runs/retrained-01 --out runs/retrained-eval-01
& $py -m harness verify runs/retrained-eval-01
```

新训练写入单独目录，保留发布时的三个快照。训练仅使用训练分布和 16 个开发样本，模型选择根据开发成功数及开发回报。仅比较冻结模型时可以直接执行第一组命令。

## 重放历史教学工况

```powershell
& $py -m harness cartpole-pid-lqr --out runs/lesson-pair-01
& $py -m replay --episodes runs/lesson-pair-01/episodes.jsonl
```

原有 LQR 权重和初态滑块保存在[离线教学页](../examples/lqr-lab.html)。可单独验证它与 Python 的时间、状态、推力和限幅是否一致：

```powershell
& $py -m harness cartpole-lqr --out runs/lesson-lqr-01
node tools/check_lqr_animation.cjs examples/lqr-lab.html runs/lesson-lqr-01
```
