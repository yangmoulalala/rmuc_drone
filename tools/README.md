# 开发工具

从项目根运行；仿真使用`.venv/bin/python`，板端工具使用安装Paramiko等依赖的Python。策略专属代码、评估与最佳记录统一在`strategies/`，共享训练实现位于`train/`。

| 用途 | 入口 |
|---|---|
| 并行Viewer与SSH | `live_preview.py --port 8765 --every 8`、`board_ssh.py` |
| 板端负载/部署/回滚 | `benchmark_board.py`、`deploy_onboard.py` |
| 退出/卡死/Viewer验收 | `test_board_runtime.py`，`--viewer-only`仅测Viewer |
| 棋盘、测距、模型准备 | `calibrate_camera.py`、`check_camera_range.py`、`prepare_camera_bench.py` |
| 推力与手飞日志 | `fit_thrust.py`、`flight_speed_summary.py` |
| 通用三策略评估/C导出 | `eval_hardware.py`、`export_candidate.py`、`thrust_adapter.py` |
| 配置与观测域 | `audit_gap_domains.py`、`diagnose_current_policy.py` |
| 代价及环境回归 | `costcheck.py`、`costorder.py`、`test_simulation.sh` |
| 当前部署报告 | `build_report.py` → `work/report.html` |
| 完整回放/核对/网页 | `replay.py`、`check_replay.py`、`build_replay.py` → `work/replay.*` |

`test_*.py`是维护中功能的回归。几何渲染默认临时目录，加`--output-dir`可保留图。旧报告模板、debug/参数扫描及旧训练shell已移出项目。

只看相机检测画面、无需飞控连接时运行：

```sh
python3 tools/live_preview.py --mode shadow --port 8765 --every 4
```

该模式暂停常驻策略，由独立 `--output shadow` 进程采集并检测，不发送 RC 控制，退出后恢复原服务。允许接替已确认 `output_enabled=0` 的无飞控启动进程；正常运行的策略仍需未ARM且接管关闭，不能用其他 PID 的旧日志代替当前进程检查。默认 `--mode viewer` 继续只读共享画面，适用于观察正在运行的策略。
