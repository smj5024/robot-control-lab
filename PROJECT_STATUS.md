# Cubini 交接摘要

## 当前进度

第一阶段四种数学模型、轻量 SDK 和官网已合入，第二阶段已有 MuJoCo 与轮式预测原型。
倒立摆实验保留无噪声基准 `cart-clean-v1`，网页增加独立教学噪声对照 `lab-noise-v1`。
固定串级 PID 2、离散 LQR 8。三个控制器直接使用无噪声测量，执行器与判据共用。
当前唯一倒立摆 MPC 规划 12 拍绝对推力。起步权重 (145, 4, 590, 0.1)，力差权重 1.5。
近直立权重 (380, 50, 2000, 0.09)，力差权重 3.05。两段 R 均为 1。
无约束且采用 LQR 原权重和 Riccati 终端代价时，首拍增益误差小于 1e-8。

历史固定权重实验已完成 640 个工况配对复验。PID、LQR、MPC 通过
566、558、608 例。MPC 优势集中在推力变化受限，窄轨少通过 12 例。
本轮仅为独立开发数据，无独立正式验收或真机结论。
五页演示 `docs/lab.html` 只展示这三种方法。第二页分开标注测量和电机噪声，
第三页和第五页可在直接测量、KF 15 Hz、KF 75 Hz 间切换，控制均为 15 Hz。
网页双噪声教学样本 64 例，依次为 21 / 22 / 22、31 / 35 / 25、60 / 61 / 53 例达标。

已合入 lab-feedback-v1。四状态共用自适应卡尔曼估计。75 Hz 采样需要额外读数，
按上拍实加力对齐。检测到冲击时用最新一次测量重新校正，保留上拍的后验起点。
最终独立批次每组 64 例，双噪声时 PID 从 24 提到 54，LQR 从 21 提到 57，
MPC 从 17 提到 43。三者撤力后分别有 64、64、62 例曾恢复。详见
`docs/experiments/cart-feedback.md`，无噪声基准见 `docs/experiments/cart-clean.md`。
旧噪声与滤波实验保留原入口，见 `docs/experiments/noise-archive.md`。

本轮 mpc-kf75-v1 固定 KF 75 Hz，在接近直立时提高 MPC 车位、车速和摆角权重，
保留起步与强冲击时的原参数。九组候选，2,400 回合开发，冻结后 4,608 回合复验。
双噪声达标 134 → 148 / 192，六组 869 → 945 / 1,152，撤力后首次恢复 181 → 189 / 192。
双噪声末段实加力差增加 3.80%，请求力差增加 12.76%。仅通过 5% 实加力折中条件，
严格条件未通过。经项目负责人选择，现用分段调权 MPC，原方案只在历史复算中出现。
SDK 入口为 robot_control_lab.cartpole_mpc.CartpoleMPC，仿真入口为 harness.cartpole_default。
详见 `docs/experiments/mpc-kf75.md`。

首个样机位于 `example/powsos_balance`。完成两份 STM32F103RB 固件的编译与电脑测试，
诊断版不链接点动模块。台架版只允许受限单轮点动。硬件与自平衡尚未验证。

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
python -m harness.feedback_study --out runs/reproduce-feedback-dev
python -m harness.feedback_study --validation --out runs/reproduce-feedback-check
python -m harness.feedback_study --dense --out runs/reproduce-dense
python -m harness.impact_study --workers 2 --out runs/reproduce-impact
python -m harness.noisy_mpc_study --workers 4 --out runs/reproduce-mpc-dev
python -m harness.noisy_mpc_study --validation --workers 4 --out runs/reproduce-mpc-check
```

按实验核对开发输出 `selection.json` 与 configs 下的 clean-selected.json、
feedback-selected.json 或 noisy-mpc-selected.json。带噪 MPC 仅用 comparisons.json
判断新旧配对增益，须同时核对 improved 和相应的平稳性条件。
演示数据可用新生成的脚本与 `docs/clean-results.js` 核对。仓库外安装可使用
`python -m pip wheel --no-deps .` 构建，再在独立环境装 wheel 与 linear 依赖。
含真实机型的离线资源测试需要 `RCL_MUJOCO_MODELS` 指向模型根目录。

```shell
node tools/check_cubini_motion.cjs docs/cubini-motion.js
node tools/check_lab_sim.cjs docs/lab-sim.js docs/lab-art.js
node tools/check_lab_noise.cjs docs/lab-sim.js --check docs/noise-results.js
node tools/check_feedback_sim.cjs docs/lab-sim.js
node tools/check_lab_ui.cjs docs/lab.html docs/lab-sim.js docs/lab-art.js docs/clean-results.js docs/lab.js
```

## 下一步

按 example/powsos_balance/README.md 核对丝印、SWD 针序和控制板供电，备份后先验证
诊断版，再确认 IMU 轴向和轮向。尚不能把仿真力指令用于步进电机。

调参组和独立复验组均已用完，只能复算。下一轮另登记种子、预算和约束。
下一步可把请求力差也列为明确约束，比较回读误差、延时和相关噪声下的纠偏能力。
高频方案的成绩包含额外观测收益，不能归因于只换滤波器。
带噪声研究及原始 servo-v1 的保留工况不再用于选参。轮式迁移和世界模型另行推进。
本轮由未参与开发的独立 Codex 会话复验，未调用 Antigravity。下次任务按 AGENTS.md 重新明确分工。
