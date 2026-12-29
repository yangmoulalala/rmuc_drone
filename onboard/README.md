# RV1103 机载程序

`onboard/` 是 RV1103 机载自主控制与视觉栈源码目录，采用单一统一核心 `autopilot_core.c` + 10 态目标相对像素空间 ESKF `target_eskf.c`（真机 `drone_shadow.c` 与 3D 仿真 `full_sim_bridge.c` 100% 共享）。

## 模块组成

| 功能 | 源码入口 |
|---|---|
| 主循环、传感器接入与真机薄 HAL | `drone_shadow.c` |
| 统一自主飞控核心（全自主巡航 / 漏斗搜索 / 对准 / 突击 / 弹道 / 改平 / 退回 / 反乌龟 / 低电降落） | `autopilot_core.c/.h` |
| 10 态目标相对像素空间 ESKF（含 `armor_yaw_rad` 法向估计与正交 4 端点更新） | `target_eskf.c/.h` |
| 3D 仿真 C 共享库桥接（`libfull_sim.so`） | `full_sim_bridge.c` |
| MTF02P 接收与后台采样（自动识别 Micolink `0x51` 与 MSPv2 `0x1F01/0x1F02`，软辅助降级） | `mtf02.c/.h`、`mtf_link.c/.h` |
| 100 Hz 飞控快照与串口线程（V2 默认 2000000 / V1 921600，支持 `0x2F31` v1/v2 气压计、`0x2F32` 直驱与 `MSP_ALTITUDE`） | `msp.c/.h`、`fc_link.c/.h` |
| 输出准入、安全护栏与推力/角速度逆映射（V2 2S 2.92 N @ 7.6 V / V1 1S 2.05 N @ 3.5 V） | `control_guard.c/.h`、`flight_safety.c/.h`、`flight_control.c/.h`、`thrust_map.h` |
| 后台相机采集与 NEON 单遍 RAW10/NV12 稀疏检测（红/蓝灯条 + 基地绿灯） | `camera_worker.c/.h`、`raw10.c/.h`、`vision.c/.h`、`camera_model.c/.h` |
| 遥测持久记录、并行预览与双 LED 状态指示 | `flight_recorder.c/.h`、`viewer_ipc.c/.h`、`viewer_stream.c`、`led_status.c/.h` |
| 单元测试套件 | `tests/`（`make -C onboard test`） |

视觉算法说明见 [视觉说明](../docs/vision.md)，硬件标定见 [标定说明](../docs/hardware-calibration.md)。

## 飞控与连接

V2 默认飞控为 Betaflight 2026.6.2 / API 1.48 / `LYIF722DUAL`（STM32F722 + ICM42688P + DPS310 气压计，支持 2 Mbps 串口、`0x2F30` 100 Hz 快照、`0x2F31` v2 气压计与 **`0x2F32` 原生直驱角速率+推力帧**，自动兼容原厂 115200 固件回退至 `MSP_SET_RAW_RC`）；V1 为 `BETAFPVG473`（编译参数 `-DDRONE_HW_VERSION=1`）。固件补丁与重建见 [固件说明](../firmware/betaflight/README.md)。UART4 `/dev/ttyS4` 连接飞控（V2 默认 `2000000/8N1`，可用 `DRONE_FC_BAUD=115200|921600|2000000` 切换），UART3 `/dev/ttyS3` 连接 MTF02P `115200/8N1`。

接管使用 AUX2（飞控模式 ID 50）；四主通道 MSP 掩码 15，AUX 由接收机直通控制。

## 相机与运行参数

V2 默认采用 SC3336 `1152×320` RAW10 @ 92.6 FPS（2× 横向 / 4× 纵向全视场抽样，`VISION_Y_SCALE=2.0`，`HTS=1350 / VTS=360 / VBLANK=40`，行周期 30.0 µs，CIF `/dev/video0`，曝光 70、增益 284；需安装 `onboard/build/arm/sc3336-widefov.ko`）。V2 相机正装 `CAMERA_SENSOR_ROLL_DEG=0`、上仰 12°、光心位于飞控前 50 mm / 上 20 mm（V1 为 0° 正装、上仰 14°）；总重 108 g（2S 520 mAh），MTF02P 位于机腹质心正中（`MTF02_OFFSET_X_M=0.0`）；Viewer 显示旋转独立于控制坐标。目标板 135×125 mm、灯条 56 mm，V2 硬件参数位于 `cfg/hardware-v2.json`（V1 参数保留在 `cfg/hardware-current.json`）。

`camera_config.sh` 从 `/oem/drone/camera_mode`、`/oem/drone/camera_model_<mode>_1152x320`、`/oem/drone/runtime_params` 和 `/oem/drone/mtf_calib` 加载全部运行参数：
- `takeoff_altitude`、`aim_altitude`、`mission_profile`（`local_floor` / `same_side_pad1` / `cross_arena_pad2` / `cross_arena_20m`）、`route_waypoints`
- `strike_speed_m_s`、`cruise_speed_m_s`、`retreat_speed`、`impact_g`
- `low_battery`、`max_turtle`、`target_color`（`red` / `blue`）

不要在线卸载/解绑相机驱动，也不要在运行程序占用相机时并行查询 `/dev/video0`。

## 控制核心要点

- **`autopilot_core.c`**：远距离绿灯归航启用巡航阻力前馈（`c1_h_ff=0.20`）、满额巡航速度上限（至配置 `cruise_speed_m_s`）并消除远距持续摇头；撞击恢复阶段启用 `FLIGHT_SAFETY_IMPACT_ARREST`（容忍 75° 倾角主动改平、偏航角速率置零保 1S 混控余量、背向靶面下坠时平滑提升保底升力防止自由落体），结合 SO(3) 陀螺超前补偿、冲刺 70 ms 俯仰速度超前与末段弹道抬头限幅（`af_min=-0.85 m/s²`、正中心 `rel_z->0` 瞄准）、两阶段退回/前倾刹车视觉重捕（盲退阶段温和横向阻尼与保升力倾角限幅）以及锚定后 `AP_STANDOFF_ALIGN` 失锁定高保持（`>350 ms` 锁定 `aim_altitude_m`、`>2.2 s` 自动回退 `AP_LONG_RANGE_FUNNEL` 扫描重搜）。
- **`target_eskf.c`**：10 维状态（含 `armor_yaw_rad` 靶板法向），采用中心方位 + 逆跨度精确线性化横纵基线 `(u_c, v_c, d_u, d_v)` 正交 4 端点更新消除滚动快门/横滚延迟导致的单帧深度跳变与右灯条拒收，匹配真机低速水平阻力 `0.15..0.25 s^-1` 与机动降噪 `q_ba`；融合飞控 DPS310 气压计（地面怠速归零、稳态悬停下洗直流偏置在线跟踪、大油门瞬态吸压门控、ToF 台阶/真实下坠仲裁否决误上升棘轮，以及弱 ToF 兜底定高/垂直速度融合）；绿灯世界系射线带空间连续性门控（拒收单帧 `>8°` 跨源跳变、连续 `>=6` 帧才无冲击切源）与低通平滑；采用非对称地形台阶/斜坡吸收（严格限制上升棘轮、撞击后 1.2 s 锁定、低 AGL 快速衰减脱锁、台阶回跳无速度尖峰重对齐与下坠期 `vz` 符号一致性保护）及盲视靶高锚定，每次撞击膨胀 `P[9][9]` 消除无磁力计航向漂移。

历次真机试飞发现的根因与设计红线见 [试飞 Bug 日记](../docs/flight-bug-journal.md)。

## 状态与日志

状态 `/tmp/drone-policy.status` 每秒刷新，运行日志 `/tmp/drone-policy.log` 按 1 MiB 轮转，监督日志 `/tmp/drone-supervisor.log`。`S99droneuart` 与 `policy_supervisor.sh` 通过 `mount_sdcard.sh` 自动挂载 MicroSD 至 `/mnt/sdcard`：若可写，飞行日志写入 `/mnt/sdcard/drone-logs/drone-flight.jsonl`（上限 32 MiB，每次启动自动归档旧日志为 `flight-XXXX.jsonl` 不覆盖）；无卡时回退 `/userdata/drone-flight.jsonl`（384 KiB）。普通记录约 10 Hz，ARM 或激活状态另有 70 Hz `mission_diag`。按 `boot_id` 与 `pid` 区分运行。

## 自启、维护与构建

`S99droneuart` 加载 UART4/UART3、挂载 MicroSD 并立即后台拉起 `/oem/drone/start_policy.sh`（电池上电至 `ready_idle` 约 15 s）。监督进程在程序退出或控制循环心跳约 10 s 不前进时自动重启。

```sh
# 原生全量编译、单元测试 + 3D 仿真库 + RV1103 ARM 交叉编译
make -C onboard all test arm
```

`fc_setup` 用于独占串口检查或台架联调。

## 双 LED 运行状态指示（RV1103）

`led_status.c` 驱动 ACT（GPIO118）与 USER（GPIO34）两路状态灯：

| 状态 | ACT (GPIO118) | USER (GPIO34) | 含义 |
|---|---|---|---|
| 启动中 / 未运行 | 系统活动 / 5 Hz | 灭 | Linux 或程序启动中，禁止解锁 |
| 传感/电池未就绪（`not_ready`） | 4 Hz 快闪 | 灭 | 飞控/电池/测距/相机未就绪，不会接管 |
| **就绪待飞（`ready_idle`）** | **1 Hz 慢闪** | **常亮** | **自检通过，可解锁并拨 OVERRIDE** |
| 预飞陀螺校准（`preflight_calib`） | 双闪 | 5 Hz 快闪 | 静止校准中（约 0.85 s） |
| **自主接管飞行（`active_hover`）** | **常亮** | **2 Hz 闪烁** | **正在输出自动 RC（起飞/巡航/搜索）** |
| 目标锁定/打击（`active_locked`） | 常亮 | 8 Hz 急闪 | 锁定目标对准/突击/后撤中 |
| 低电迫降/翻身（`warning_land`） | 8 Hz 急闪 | 8 Hz 反相交替闪 | `AP_LOW_BAT_LAND` 或 `AP_GROUND_TURTLE` |
| 故障/停发（`fault`） | 灭 | 三连脉冲告警 | 相机故障或 `AP_FAULT_DISARM` |
