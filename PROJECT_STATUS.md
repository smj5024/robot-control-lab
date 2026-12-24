# Cubini 交接摘要

## 当前进度

第一阶段四种数学模型、轻量 SDK 和官网已合入。第二阶段已有 MuJoCo 与轮式
预测原型。整理前的 `5268769` 包含倒立摆 servo-v1，96 个保留工况、18 个配置，
共 1728 回合。PID 2 与 LQR 8 各成功 77 次。此组已用，只可复验。

倒立摆 cart-estimation-dev-v1 固定 LQR 8，完成 288 条同输入回放、1,728 次闭环
和 864 次通道诊断。三档噪声下现有观测器通过 43/144，KF 与 EKF 各 46/144。
未知脉冲下递推滤波恢复较差，保留现有默认方案。这批仅作开发对照。

cart-kalman-qr-v1 延续 LQR 8，以 288 个新开发工况比较九组固定协方差及原观测器、
原 KF、EKF。按预先约定的角度误差、恢复和闭环规则冻结 q22。预审 d669f03 后运行 768 个独立工况。
原 KF 通过 308 例，q22 通过 318 例。外力恢复 58 → 74 例，纯噪声角速度估计
稍差，保留原默认观测器。摘要见 docs/experiments/kalman-qr.md。

cart-innovation-v1 固定 LQR 8，开发组 288 例选定 a12。预审 061acea 后独立验证
1,152 个工况。原观测器、q22、a12 通过 432、447、455 例，外力恢复 121、102、126 例。
a12 两项摆杆估计更准，总成功率差的区间跨零，保留原默认方案。
详见 docs/experiments/innovation.md。

cart-jitter-v1 固定 LQR 8 和 a12。开发诊断 192 例中，仅消除摆角测量噪声后
车速超限从 106 例降至 25 例。384 例选定 g13，预审 c9c81fe 后独立验证 1,536 例。
通过数 548 → 604，外力恢复 165 → 188，推力抖动降低 6.70%。车速 RMS 上升 3.62%，
位置超限增多，保留原默认方案。详见 docs/experiments/jitter.md。

cart-mpc-v1 固定 LQR 8 与 a12，576 个新开发工况选出三拍约束 MPC m33。
另用 1,536 个新工况复验，g13 与 m33 成功 624、631 例，推力抖动下降 7.27%。
车速超限 676 → 656，车位超限 702 → 714，外力恢复 186 → 172（各 256 例）。
未通过联合目标，不替换默认控制器。详见 docs/experiments/cart-mpc.md。

cart-recovery-v1 固定 LQR 8 与 a12，768 个开发工况选出研究对象 r22。
1,920 个新工况复验，g13、m33、r22 成功 834、830、821 例，恢复 252、240、253 例。
预审 1b49a7b 后，2,304 个正式诊断工况成功 1,049、1,027、1,014 例，
外力恢复 286、275、296 例（各 384 例）。r22 相对 m33 车位超限少 13 例，
车速超限多 42 例，末段抖动高 8.59%，未达标，保留原默认方案。
详见 docs/experiments/cart-recovery.md。

cart-brake-v1 固定 LQR 8、a12 与 m33 稳态。1,152 个开发工况选出 b12。
另用 1,536 个新工况复验，g13、m33、r22、b12 成功 682、665、663、664 例。
外力恢复 199、188、194、188 例，持续 58、59、44、53 例（各 256 例）。
预审 08a88b9 后，2,688 个新正式工况中四者成功 1,163、1,154、1,138、1,155 例，
恢复 346、307、349、329 例，持续 98、95、79、90 例（各 448 例）。
b12 对 m33 两段抖动降低，恢复增加 22 例，未证实车位与闭环成功率改善。
不更换默认控制器。详见 docs/experiments/cart-brake.md。

cart-stability-v1 在 480 例新外力和同种子无外力对照中检查回稳后的测量噪声。
m33 恢复 341 例，持续 3 秒仅 9 例。理想消除两路角测量噪声后为 205 例。
cart-fallback-v1 用 1,152 个新工况检验两种速度冲突处理。g13、m33、relax、edge
成功 481、479、481、481 例。速度越线下降，车位与姿态代价上升，两种均未达标。
仅作开发研究，保持默认不变。详见 docs/experiments/cart-stability.md。

cart-phase-kf-v1 固定 LQR 8、m33，完成两路角测量的同拍诊断，
768 个开发工况比较原 a12 和 9 个新配置。冻结 k31 后另跑 2,688 个新工况，
成功 1,070 → 1,078，外力恢复 290 → 302，恢复后连续 3 秒保持均为 11/448。
末段与撤力后推力抖动上升，未达联合目标，保留原默认控制器与基准。
详见 docs/experiments/cart-phase-kf.md。

cart-gated-kf-v1 沿用 LQR 8 和 m33。2,304 个开发工况拆开基础方差和推力追加项，
三个新候选都未达标。按预先规则对 smooth 作独立诊断。3,072 个全新工况中，
a12、k31、smooth 成功 1,390、1,401、1,379 例，外力恢复 371、377、373 例，
恢复后连续 3 秒保持 9、11、9 例（各 512 例）。smooth 比 k31 撤力后力差小 2.07%，
未改善持续稳定，保留原基准。详见 docs/experiments/cart-gated-kf.md。

cart-free-mpc-v1 固定 a12，1,920 个开发工况比较三条基线、单独解除 m33
推力偏差限制与八套独立线性 MPC。均未达到联合要求，选 h12 作独立诊断。
3,072 个新工况中，LQR 8、g13、m33、released、h12 成功 1244、1352、
1347、1316、1169 例。512 例外力中恢复 363、380、361、350、331 例，
再守 3 秒分别为 4、13、13、16、4 例。保留原基线。详见 docs/experiments/cart-free-mpc.md。

Cubini 官网三段概念演示共用 WebGL 2 渲染器。运动计算在 cubini-motion.js，
机身与轮腿在 cubini-model.js，地形与远景分别在 cubini-ground.js 和
cubini-landscape.js，镜头与播放由 spirit-reels.js 和 spirit.js 负责。
运动轨迹和简化接触只供方案展示，不进入正式实验。

五页演示（docs/lab.html）对 PID 2 与 LQR 8 各保留唯一默认参数（移除复调与自定义下拉，保留实时滑块/数值调参与重置）。
第二页提供 LQG 入口并标明框图为自适应滤波 a12 与预测推力修正 g13 扩展；第三页为“LQG 与扩展”模式
（`?policy=lqg#slide-3` 直达标准 LQG `q22`，`?policy=guard#slide-3` 保留默认同噪对比 `a12 + g13`），
以可读中文“控制方案”在同一初态与固定种子可复现噪声下对比标准 LQG（q22）、自适应扩展（a12）与自适应+修正（g13），
支持“末 2 秒”视角查看真车速（±5 cm/s 限值）与推力修正差别（非线性且限幅，教学单次与正式实验分开）。
第五页默认展示训练曲线与 servo-v1 的 96 例成绩，可切换查看 cart-jitter-v1 的 1,536 例独立抗扰对照及代价
（原观测器单列，不称 LQG，不与 96 例混算）。协议、计分和权重保持原值。实际版本看 `git log -1`，
分支差异看 `git log --oneline origin/main..HEAD`。研发使用 codex/dev，独立复验和合并以最新提交为准。

## 复现与检查

在完整克隆的根目录建立 Python 虚拟环境，安装 `python -m pip install ".[dev,linear]"`。
接手和基础复验不需要历史任务、实验输出或网站目录。

```shell
python -m harness.governance resume
python -m harness.governance check
python -m pytest -q
python -m harness.servo_tune --replay
python -m harness.estimation_study --out runs/my-estimation
python -m harness.estimation_study --verify runs/my-estimation
python -m harness.kalman_study --out runs/my-kf-dev --workers 4
python -m harness.kalman_study --verify runs/my-kf-dev --workers 4
python -m harness.kalman_study --holdout --out runs/my-kf-check --workers 4
python -m harness.kalman_study --holdout --verify runs/my-kf-check --workers 4
python -m harness.innovation_study --out runs/my-innovation-dev --workers 4
python -m harness.innovation_study --verify runs/my-innovation-dev --workers 4
python -m harness.innovation_study --holdout --out runs/my-innovation-check --workers 4
python -m harness.innovation_study --holdout --verify runs/my-innovation-check --workers 4
python -m harness.brake_study --out runs/brake-dev --workers 6
python -m harness.brake_study --split replica --out runs/brake-replica --workers 6
python -m harness.brake_study --split holdout --out runs/brake-holdout --workers 6
python -m harness.stability_study --out runs/my-stability --workers 5
python -m harness.stability_study --verify runs/my-stability --workers 5
python -m harness.stability_fallback --out runs/my-fallback --workers 5
python -m harness.stability_fallback --verify runs/my-fallback --workers 5
python -m harness.phase_probe --out runs/my-probe
python -m harness.phase_study --workers 5 --out runs/my-phase-dev
python -m harness.phase_audit runs/my-phase-dev
python -m harness.phase_study --workers 5 --split validation --out runs/my-phase-check
python -m harness.phase_audit runs/my-phase-check
python -m harness.gated_study --workers 6 --out runs/my-gate-dev
python -m harness.gated_study --audit runs/my-gate-dev
python -m harness.gated_study --split validation --workers 6 --out runs/my-gate-check
python -m harness.gated_study --split validation --audit runs/my-gate-check
python -m harness.free_study --workers 6 --out runs/my-free-dev
python -m harness.free_study --audit runs/my-free-dev
python -m harness.free_study --split validation --workers 6 --out runs/my-free-check
python -m harness.free_study --split validation --audit runs/my-free-check
python -m harness.recovery_study --out runs/recovery-dev --workers 5
python -m harness.recovery_study --split replica --out runs/recovery-replica --workers 5
python -m harness.recovery_study --split holdout --out runs/recovery-holdout --workers 5
python -m harness.mpc_study --out runs/mpc-dev --workers 5
python -m harness.mpc_study --split replica --out runs/mpc-replica --workers 5
python -m harness.jitter_probe --out runs/my-jitter-probe --workers 5
python -m harness.jitter_probe --verify runs/my-jitter-probe --workers 5
python -m harness.jitter_study --out runs/my-jitter-dev --workers 5
python -m harness.jitter_study --verify runs/my-jitter-dev --workers 5
python -m harness.jitter_study --holdout --out runs/my-jitter-check --workers 5
python -m harness.jitter_study --holdout --verify runs/my-jitter-check --workers 5
python -m robot_control_lab compare --out runs/my-benchmark
python -m robot_control_lab verify runs/my-benchmark
```

状态估计开发组无需历史记录。旧超时归因另用 `python -m harness.servo_diagnosis 旧归档目录`
只读分析，缺少旧归档时跳过此项。原整定开发组应重现 20 组各 64 回合，PID 2 和 LQR 8 都成功 53 次。
四模型基准应有 768 回合。核对正式组请按 harness/PROTOCOL.md 使用带预审提交的
完整 Git 历史。配置和校验清单在 configs，评测必须使用新输出路径。

`check` 只检查工程规范与冻结文件。servo-v1、固定 KF、自适应 KF 与推力修正评测核对
`configs/servo-approval.json`、`configs/kalman-qr-approval.json`、
`configs/innovation-approval.json` 和 `configs/jitter-approval.json` 的独立预审提交，
缺记录或依赖有改动时停止。
预审仅允许复算该版实验。提交合入还需独立终审、CI 通过和产品负责人授权。
训练中断仅在配置相同且断点完备时用原目录和 `--resume`。

网站改动另运行 `node tools/check_cubini_motion.cjs docs/cubini-motion.js`、
`node tools/check_lab_sim.cjs docs/lab-sim.js docs/lab-art.js` 与
`node tools/check_lab_ui.cjs docs/lab.html docs/lab-sim.js docs/lab-art.js docs/lab-learning.js docs/lab.js`，
打开 docs/index.html 与 docs/lab.html 检查三维演示及五页 LQG 与扩展对照，切换投影、方案并拖动时间轴。
发布清单见 .github/workflows/pages.yml，离线副本也要包含 vendor 和许可文件。

## 下一步

先核实分支和独立终审。固定与自适应 KF 的保留组均已使用，仅供复验。
推力修正保留组也仅供复验。MPC 的开发复验数据不可用于选参。
分阶段回中和渐进制动 MPC 的正式组已用，仅供复验。
暂停局部调权和限速分支。稳定诊断与冲突试验的开发随机源均已使用。
分阶段滤波已完成独立开发复验。诊断、开发和复验三组仅供复算，禁止回流选参。
受扰确认的开发和复验数据均已使用，只允许复算。首次中断时附加方差已经归零。
独立 MPC 对照的两批工况仅供复算。已完成开发自测，尚未独立终审，不进入正式组。
后续另登记新工况，优先区分车位、车速首先越线，检查回稳时的双向余量。
锁腿平地迁移已有 312 个开发回合，尚无专训结论。先登记新工况，
禁止根据既有保留组调参。第二阶段仍需扩展地形、时长和种子，DreamerV3 未实训。
带真实模型的测试另需训练和仿真依赖及 `RCL_MUJOCO_MODELS` 指向本机模型目录。
