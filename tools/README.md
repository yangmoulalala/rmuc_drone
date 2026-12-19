# 工具入口

从项目根目录运行：

| 用途 | 命令 |
|---|---|
| 统一 WebUI（真机操作台 + 按需 3D 仿真 + 统一参数） | `.venv/bin/python -m tools.webui --port 8770` |
| 命令行无头 3D 纯自主仿真验证 | `.venv/bin/python -m tools.webui --headless --preset cross_arena_20m_to_base_plus_x --duration 28` |
| 80 局 4 场景多随机种子 3D 压测套件（支持 `--no-flow` / `--no-tof` / `--no-green` 故障注入） | `.venv/bin/python -m tools.eval_suite --seeds 20 --workers 4 --strike-speed 1.45` |
| 真机飞行 JSONL 离线合并回放 | `.venv/bin/python tools/replay_real_log.py work/real-flight-logs/<dir>/flight-XXXX.jsonl` |
| 真机离线时序与发送间隔统计 | `.venv/bin/python -m tools.metrics work/real-flight-logs/<dir>/flight-XXXX.jsonl` |

## 模块结构

- `webui.py`：统一 WebUI HTTP 入口，启动即用（3D 仿真在页面按需启停）。
- `webui.html`：前端控制台，顶部在「真机操作台」「3D 仿真平台」「程序参数」三页间切换。
- `real_backend.py`：真机 SSH、实时画面、V4L2 调参、交互式相机/光流标定与 `/oem/drone` 参数配置后端。
- `sim_backend.py`：RMUC 2027 3D 仿真按需启停管理与 headless 评估后端（100% 走单一 `autopilot_core` 自主栈）。
- `eval_suite.py`：多随机种子 × 4 场景（`3m_frontal`、`3m_oblique`、`12.5m_pad2`、`20m_cross_arena`）多进程闭环压测与 Wilson 95% CI 汇总。
- `replay_real_log.py`：合并轮转 `drone-flight.jsonl*` / `flight-XXXX.jsonl`，按 `boot_id` 离线复现真机异常帧与时延分布。
- `metrics.py`：按 `boot_id`/`pid` 统计相机时序、RC 发送间隔与丢包情况。
- `live_preview.py`：WebUI 共用的预览帧解析与图像叠加（装甲板、基地绿灯与自主状态 HUD）。

## WebUI 主要功能

打开 `http://127.0.0.1:8770/` 后默认进入 **「真机操作台」**：

- **真机连接与实时画面**：单 SSH 复用连接，支持 Viewer 共享画面（不中断策略）、Shadow 独占台架预览、180° 显示旋转、JPEG 快照与策略服务启停。
- **模块任务测试**（视频下方折叠面板）：
  - **相机传感器调参**：通过 `/dev/v4l-subdev2` 实时读写 SC3336 `exposure`、`analogue_gain`、`vertical_blanking`（不触碰 `/dev/video0`）。
  - **交互式棋盘格标定**：默认棋盘格内角点为 10 列、7 行，格长 15 mm。实时渲染识别出的角点、采集样本、求解内参/畸变并一键写入 `/oem/drone/camera_model_<mode>_800x424`（归档至 `work/calibration/`）。
  - **交互式 MTF02P 光流标定**：采集悬空旋转、已知距离平移与静态校验片段，辨识 `mtf_alignment`、`mtf_flow_delay_ms`、`mtf_flow_scale`、`mtf_rotation_deg` 并一键写入 `/oem/drone/mtf_calib`。
- **3D 仿真平台**：按需启动/停止基于 MuJoCo/BVH + OpenGL + `libfull_sim.so` 的全自主 3D 仿真，支持场景切换、随机种子锁定、硬件域随机化重采样与故障注入（翻机反乌龟、相机卡死、低电降落、侧风）。
- **统一「程序参数」页（真机 & 仿真共用）**：集中配置 `aim_altitude`、`takeoff_altitude`、`mission_profile`、`route_waypoints`（含一键红/蓝 Y 镜像）、`strike_speed_m_s`、`cruise_speed_m_s`、`retreat_speed`、`impact_g`、`low_battery`、`max_turtle`、`target_color` 与 `camera_mode`；保存至 `cfg/runtime-params.json` 时自动热同步 3D 仿真，并可一键同步写入真机 `/oem/drone/runtime_params` 或从真机读取。
