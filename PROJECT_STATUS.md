# Cubini 交接摘要

## 当前进度

第一阶段四种数学模型、轻量 SDK 和官网已合入，第二阶段已有 MuJoCo 与轮式预测原型。
倒立摆实验保留无噪声基准 `cart-clean-v1`，网页增加独立教学噪声对照 `lab-noise-v1`。
固定串级 PID 2、离散 LQR 8。三个控制器直接使用无噪声测量，执行器与判据共用。
MPC 独立优化 12 拍绝对推力，Q 对角线为 (145, 4, 590, 0.1)，R=1，力差权重 1.5。
无约束且采用 LQR 原权重和 Riccati 终端代价时，首拍增益误差小于 1e-8。

已完成三轮九组开发选参和冻结后的 640 个新工况配对复验。PID、LQR、MPC 通过
566、558、608 例。MPC 优势集中在推力变化受限，窄轨少通过 12 例。
本轮仅为独立开发数据，无独立正式验收或真机结论。
五页演示 `docs/lab.html` 只展示这三种方法。第二页分开标注测量和电机噪声，
第三页可切换噪声和放大末段。第四页对照计划与实加力。第五页分别展示两批数据。
四组教学工况各 64 例，噪声叠加时达标 21、22、18 例，未达标均为超时。
新教学样本只做对照，未修改控制器或冻结参数。
新一轮设计、调参记录和完整指标见 `docs/experiments/cart-clean.md`。
旧噪声与滤波实验保留原入口，见 `docs/experiments/noise-archive.md`。

## 复现与检查

在虚拟环境安装 `python -m pip install ".[dev,linear]"`。以下 Python 检查与复算不需要
docs 或以前的实验输出。每次使用新路径，不覆盖历史记录。

```shell
python -m harness.governance resume
python -m harness.governance check
python -m ruff check .
python -m ruff format --check .
python -m mypy robot_control_lab harness controllers --exclude "(training|mujoco_lab|world_model)"
python -m pytest -q
python -m harness.clean_study --out runs/reproduce-clean-dev
python -m harness.clean_study --validation --out runs/reproduce-clean-check
python -m tools.export_clean runs/reproduce-clean-check --out runs/rebuilt-results.js
```

开发输出 `selection.json` 与 `configs/clean-selected.json` 按 JSON 内容比较。
演示数据可用新生成的脚本与 `docs/clean-results.js` 核对。仓库外安装可使用
`python -m pip wheel --no-deps .` 构建，再在独立环境装 wheel 与 linear 依赖。
含真实机型的离线资源测试需要 `RCL_MUJOCO_MODELS` 指向模型根目录。

```shell
node tools/check_cubini_motion.cjs docs/cubini-motion.js
node tools/check_lab_sim.cjs docs/lab-sim.js docs/lab-art.js
node tools/check_lab_noise.cjs docs/lab-sim.js --check docs/noise-results.js
node tools/check_lab_ui.cjs docs/lab.html docs/lab-sim.js docs/lab-art.js docs/clean-results.js docs/lab.js
```

## 下一步

调参组和独立复验组均已用完，只能复算。下一轮另登记种子、预算和约束。
优先比较窄轨的可行性处理与制动余量，避免把末段稳定阈值误设为全程硬上限。
带噪声研究及原始 servo-v1 的保留工况不再用于选参。轮式迁移和世界模型另行推进。
本轮由未参与开发的独立 Codex 会话复验，未调用 Antigravity。下次任务按 AGENTS.md 重新明确分工。
