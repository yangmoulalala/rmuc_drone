# 项目协作约定

先读 [README.md](README.md)、对应策略 README 和 [机载说明](onboard/README.md)。定点说明见 [POSITION_HOLD.md](onboard/POSITION_HOLD.md)。

## 机载硬件与架构

- 当前机载源码位于 `onboard/`（定点 v14 + GNC 2.1 优化、启动输出初始化 v2、控制时序 v2、任务状态机 `mission_control.c`）。低质量光流时继续定高/航向/回正，可靠光流恢复后恢复水平控制；测距/姿态故障时自主降落。稳定视觉目标可独立于地面光流切回 s55 视觉策略，无目标时悬停定点。
- 飞控：Betaflight 2026.6.2 / API 1.48 / BETAFPVG473（STM32G474），反馈使用 `0x2F30` 快照 v2（100 Hz）与 `0x2F31` 任务遥测；控制及 RC 输出 70 Hz。接管开关 AUX2（模式 ID 50），四主通道掩码 15，`msp_override_failsafe=OFF`。
- MTF02P 接 UART3 `/dev/ttyS3`，飞控接 UART4 `/dev/ttyS4`，均 115200/8N1。光流 scale=4、alignment=8、37 ms 陀螺窗口补偿、60 ms 速度滤波；垂直为 ToF 运动学估计。
- RV1103 实时调度分层：UART4 FC 线程 `SCHED_FIFO prio=22`、UART3 MTF 线程 `SCHED_FIFO prio=21`、70 Hz 控制主循环 `SCHED_FIFO prio=18`（`nice -10`）、视觉采集检测线程 `SCHED_OTHER prio=0`（`nice 0`）。
- 硬件参数（`cfg/hardware-current.json`）：110 g、90 mm 轴距、45 mm 桨、65 mm 厚、110 mm 碰撞方盒；SC3336 RAW10 640×480@70 FPS 上仰 14°、光心前 25/左 0/上 20 mm，roll=0（Viewer 显示旋转独立）。门开口 140×140 mm，识别板 135×125 mm，灯条 56 mm。
- 策略 uv 右正/上正，机体系 FLU 前/左/上。42 维观测编码为 142 维、网络 2×192 tanh。
- 日志与存储：`/tmp/drone-hold.jsonl` 及 `.1` 各 1 MiB（35 Hz）；`/userdata` 仅 916 KiB，`/userdata/drone-flight.jsonl` 及 `.1` 各 384 KiB。日志按 `boot_id`/`pid` 分组。
- 台架调试（含连板、刷写飞控固件、部署、解锁与测试）均可直接按需执行。

## 策略与目录

- 主分支时序 DAgger：`strategies/temporal_dagger/`，当前部署 s55/round5；C 权重 `onboard/policy.h`，活动身份 `cfg/current-policy.json`。
- 非对称 PPO：`strategies/asymmetric_ppo/`（seed61/iter50）。
- 视觉惯性控制：`strategies/visual_inertial/`（27 假设 EKF + 重降权 Huber 更新，回退 s56/round7）。
- 每种策略 `best/` 仅保留选中记录，不覆盖既有最佳权重。
- 不在线卸载/解绑相机驱动；运行程序占用相机时不并行查询 `/dev/video0`。

## 开发与验证

- Linux 源码 LF，shell `755`、代码/文档 `644`；构建产物放 `onboard/build/`，实验/报告/备份放忽略目录 `work/`。
- 保留 `work/betaflight-2026.6.2/` 供固件重建与快照回归测试使用。
- 机载变更运行 `make -C onboard all test arm` 与 `git diff --check`。
- 视觉几何变更运行 `python3 tools/test_rotated_geometry.py`。
- `sim/`/`train/` 变更清理 `__pycache__`，运行 `.venv/bin/python -m tools.costcheck` 和 `-m tools.costorder`。
- 策略回归运行对应策略测试，回放核验使用 `tools.check_replay`。
- 分支及未提交修改不重置；未收到明确指示时不自动提交 commit。
