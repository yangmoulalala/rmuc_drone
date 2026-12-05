# 工具入口

从项目根目录运行：

| 用途 | 命令 |
|---|---|
| RMUC2027 WebUI 仿真 | `.venv/bin/python -m tools.rmuc2027_sim_server --port 8770` |
| 真机摄像头实时画面预览（共享策略画面） | `python3 tools/live_preview.py --port 8765 --every 8` |
| 真机摄像头独立画面预览（无需飞控连接） | `python3 tools/live_preview.py --mode shadow --port 8765 --every 4` |

`--mode shadow` 会暂停常驻策略，由独立 `--output shadow` 进程采集并检测，退出后恢复原服务；默认 `--mode viewer` 共享画面，适合观察正在运行的策略。
