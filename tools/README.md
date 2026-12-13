# 工具入口

从项目根目录运行：

| 用途 | 命令 |
|---|---|
| 统一 WebUI（真机操作台 + 按需 3D 仿真） | `.venv/bin/python -m tools.webui --port 8770` |
| 命令行无头 3D 纯自主仿真验证 | `.venv/bin/python -m tools.webui --headless --preset cross_arena_20m_to_base_plus_x --duration 28` |
| 80 局 4 场景多随机种子 3D 压测套件（支持 `--restrike-style conservative\|pendulum` 与 `--no-flow` / `--no-tof` / `--no-green` 故障注入） | `.venv/bin/python -m tools.eval_suite --seeds 20 --workers 4 --mode autopilot --strike-speed 2.0 --restrike-style pendulum --out work/phase3_eval_80ep_v20.json` |
| 真机飞行/定点 JSONL 离线合并回放 | `.venv/bin/python tools/replay_real_log.py work/real-flight-logs/drone-flight.jsonl* work/real-flight-logs/drone-hold.jsonl*` |
| Phase 4 实机 5 级渐进试飞与门禁验收 | `.venv/bin/python tools/phase4_flight_test.py prepare --level 1` / `analyze --level 1` / `status` |

## 模块结构

- `webui.py`：统一 WebUI HTTP 入口，启动即用（不自动启动 3D 仿真，在页面按需启停）。
- `webui.html`：前端控制台（顶部在「真机操作台」「3D 仿真平台」「程序参数」三页间切换）。
- `real_backend.py`：真机 SSH、实时画面、V4L2 调参、交互式标定与 `/oem/drone` 参数配置后端。
- `sim_backend.py`：RMUC 2027 3D 仿真按需启停管理与 headless 评估后端（默认真随机种子，支持种子锁定与 `cross_arena_20m_to_base_plus_x`）。
- `eval_suite.py`：20 种子 × 4 场景（3m 正对、3m 斜向、12.5m Pad2、20m 跨场）多进程闭环门禁压测与 Wilson 95% CI 汇总，支持 `--restrike-style conservative|pendulum` 复撞拐点风格对比及 `--no-flow`、`--no-tof`、`--no-green` 独立故障注入评估弱 MTF02P 降级表现。
- `replay_real_log.py`：合并轮转 `drone-flight.jsonl*` 与 `drone-hold.jsonl*`，按 `boot_id` 离线复现真机异常帧与时延分布。
- `phase4_flight_test.py`：Phase 4 真机 5 级试飞命令行助手（`status` 飞前健康检查与日志存储检测、`prepare --level 1..5` 一键下发机载安全门控 `level1_hover`/`level2_standoff`/`level3_single`/`full` 并归档旧日志后重启策略、`analyze --level 1..5` 自动识别 MicroSD `/mnt/sdcard/drone-logs/drone-flight.jsonl` 或 `/userdata` 路径并合并拉取 `.1` + 当前日志输出该级 Pass/Fail 门禁报告）。
- `live_preview.py`：WebUI 共用的预览帧解析和图像转换（含装甲板与基地绿色引导大灯叠加框）。旧预览网页已退役，命令行采集接口 `/status`、`/raw.nv12`、`/frame.json`、`/snapshot.jpg` 和 `/mjpeg` 仍供诊断脚本使用。

## 离线飞行安全诊断

```sh
python3 -m tools.metrics work/real-flight-logs/drone-flight.jsonl.1 \
  work/real-flight-logs/drone-flight.jsonl \
  work/real-flight-logs/drone-hold.jsonl
```

按 `boot_id` 和 `pid` 输出 JSON。相机时序只统计处于解锁接管且标记 `new_image=1` 的状态样本，报告有效样本数、P95 和最大值。`observed_rc_pauses` 以 `rc_output_active` 和 `rc_tx_us` 记录机载停发区间。`next_observed_tx_delta_ms` 是两次观测到的发送时间戳之差，取决于日志采样。飞控接收和通道状态需独立核对。按需显式追加轮转文件，报告会列出跳过的损坏记录和缺少运行标识的记录数。

## WebUI 主要功能

打开 `http://127.0.0.1:8770/` 后默认进入 **「真机操作台」**，可随时点击顶部 **「3D 仿真平台」** 按需启停仿真引擎，或进入 **「程序参数」** 统一配置真机与仿真共用的运行参数。

- **真机连接与实时画面**：单 SSH 复用连接，提供 Viewer 共享画面、Shadow 台架预览、180° 显示旋转与 JPEG 快照。

在「真机操作台」的视频下方展开 **「模块任务测试」** 可访问以下传感器工具。

- **相机传感器调参**：通过 `/dev/v4l-subdev2` 实时读写 SC3336 `exposure`、`analogue_gain`、`vertical_blanking`（不触碰运行中的 `/dev/video0`）。
- **交互式棋盘格标定**：支持在实时视频画面上直接渲染识别出的棋盘格角点与连线；采集原生分辨率帧（暗图自动拉伸检测角点）、求解内参 `(fx, fy, cx, cy)` 与畸变 `(k1, k2, p1, p2, k3)`、执行与机载 `camera_model.c` 一致的单调性校验，并一键写入 `/oem/drone/camera_model_<mode>_<w>x<h>`（自动备份旧模型并本地归档至 `work/calibration/`，可选同步 `cfg/hardware-current.json`）。
- **交互式 MTF02P 光流标定**：通过 `viewer_stream --flow /tmp/drone-flow.shm` 实时采集 70–100 Hz 光流、ToF 与飞控陀螺波形；支持采集「悬空旋转」（辨识离散轴向 `mtf_alignment` 1~8 与陀螺时间偏移 `mtf_flow_delay_ms`）、「已知距离平移」（精确求解 `mtf_flow_scale` 与安装偏角 `mtf_rotation_deg`）及「静态噪底校验」，并一键写入 `/oem/drone/mtf_calib`（自动归档至 `work/calibration/flow-*/`，可选同步 `cfg/drone-sim-profile.json`，开机由 `camera_config.sh` 自动加载）。

## 参数与仿真

- **统一「程序参数」页（真机 & 仿真共用）**：集中设置任务模式开关（`mission_enabled`）、可配置目标撞击速度（`strike_speed_m_s` 1.0–3.2 m/s，联动自适应助跑距 `d_standoff`）、跨场巡航速度（`cruise_speed_m_s` 1.2–3.5 m/s）、复撞拐点衔接风格（`restrike_style`：`conservative` 稳健对准 / `pendulum` 钟摆直转，弱 MTF02P 时自动回退保守模式）、任务航线配置（`mission_profile`：`local_floor` / `same_side_pad1` / `cross_arena_pad2` / `cross_arena_20m`）、自定义航点 `route_waypoints`（含一键红/蓝 Y 镜像）、丢失目标后悬停高度、丢目标偏航搜索速度、起飞/基准高度、撞击瞄准高度、命中撤退距离、撤退速度、撞击判定阈值、低电降落电压、最大反乌龟次数、mission 内启用 s55（默认关闭）、敌方目标灯条颜色（红/蓝切换）及相机模式；本地持久化至 `cfg/runtime-params.json`，保存时自动同步到 3D 仿真（运行中热生效），并可在真机已连接时一键写入 `/oem/drone/runtime_params`（及 `camera_mode`）或从真机拉取当前参数。
- **按需 3D 仿真**：切换至「3D 仿真平台」后点击「启动 3D 仿真」或「应用并启动」即可初始化 MuJoCo + OpenGL + 机载 C 闭环仿真（自动使用「程序参数」页中的统一配置），用完可随时点击「停止仿真」释放资源。

`--mode shadow` 会暂停常驻策略，由独立 `--output shadow` 进程采集并检测，退出后恢复原服务；默认 `--mode viewer` 共享画面，适合观察正在运行的策略。
