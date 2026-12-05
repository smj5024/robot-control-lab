# 在本机复现实验

在项目根目录运行以下 PowerShell 命令。已有的教学和正式运行保存在被 Git 忽略的 `runs/` 中，新检出目录可以用相同入口生成。每次评测使用新的输出目录。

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

在新机器上，先通过 `python -m venv .venv` 建立环境，再用 `.\.venv\Scripts\python.exe -m pip install -e ".[dev]"` 安装项目与开发依赖。Linux 和 macOS 可以将解释器路径换成 `.venv/bin/python`。
