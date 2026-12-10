# 倒立摆轨迹对比回放界面

本模块提供零外部依赖的本地 Web 回放界面，用于直接读取 `episodes.jsonl` 记录并同步对照任意两种控制器的倒立摆轨迹（默认保持教学 `lqr` / `pid` 对照，也支持正式对比中的 `ppo-seed11` / `ppo-seed22` / `ppo-seed33`）。所有状态、时间、请求推力、实际推力、结束状态与终止原因均直接来自 JSONL 文件，**不重算任何动力学**。

## 启动方式

在仓库根目录（或当前功能分支工作树根目录）运行：

```powershell
python -m replay
```

常用参数：

```powershell
# 指定本地 episodes.jsonl（不传时自动查找当前目录或主仓库的 runs/cartpole-pid-lqr-20261129/episodes.jsonl）
python -m replay --episodes D:\workroom\robot_control_lab\runs\cartpole-pid-lqr-20261129\episodes.jsonl

# 指定端口且不自动弹出系统浏览器
python -m replay --port 8765 --no-browser
```

启动后在浏览器访问终端输出的地址（默认 `http://127.0.0.1:8765/`）。也可以在页面右上角点击 **选择本地 JSONL 文件**（或直接把 `.jsonl` 拖入窗口）切换任意本地记录文件。

## 回放口径与功能

- **配对与任意双方法对比**：按 `(scenario, seed)` 配对，按现有记录的 `controller_id` 列出全部可用控制器，支持在顶部自由选择任意两种方法对照（包括教学 `lqr`/`pid` 以及正式对比中的 3 个 RL 快照 `ppo-seed11`/`ppo-seed22`/`ppo-seed33`），并支持直接互换左右顺序；当文件同时包含 `lqr` 与 `pid` 时默认选中 `lqr` 与 `pid`。某方法提前结束时，其小车与摆杆冻结在自己的末帧不外推，长轨继续走到自身终点；差值统计严格限定在两端共同观测时段 `[0, min(end_A, end_B)]` 的合并关键帧上，且与左右选择顺序无关。
- **帧与控制区间**：首帧严格取 `initial_state`；后续每帧按 `trace` 中每条记录的 `state_after.time_s` 及 `x, v, theta, omega` 回放。`requested_action` / `applied_action`（单位 N）对应各自的控制区间 `[t_prev, state_after.time_s]`；含外力脉冲记录时同步标示脉冲窗口。
- **路径与安全**：本地服务端对 `X-Episodes-Source` 采用 UTF-8 percent-encoding，支持含中文路径的默认 JSONL；前端所有工况名与控制器名均采用纯文本 DOM 渲染，不使用 `innerHTML`。
- **坐标系与单位**：向右为正；输入角度单位为 `rad`，界面展示换算为度（`°`）。
- **共用时间轴与比例**：支持切换全部工况与 `seed`；支持「同台叠加」与「上下分轨（同比例）」视图；支持播放、暂停、拖动进度条、点击/拖动曲线跳转、从头回放、首帧/上一帧/下一帧/末帧精确步进及 `0.25x`–`2x` 倍速。
- **实时与终态展示**：同步显示小车位置、速度、杆角、角速度、当前区间请求/实际推力、限幅状态与饱和次数、结束状态、结束原因以及逐帧对照核对表。

## 验证命令

```powershell
D:\workroom\robot_control_lab\.venv\Scripts\python -m ruff check .
D:\workroom\robot_control_lab\.venv\Scripts\python -m ruff format --check .
D:\workroom\robot_control_lab\.venv\Scripts\python -m pytest
```
