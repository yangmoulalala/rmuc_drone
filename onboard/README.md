# RV1103 机载程序

当前定点模式说明见[定点模式状态](POSITION_HOLD.md)。当前源码在低质量光流时保持定高、航向和回正，可靠光流恢复后恢复位置反馈或速度制动；测距/姿态异常时自主降落。接管后稳定有效目标使用s55策略，无目标定点；目标稳定恢复可独立于地面光流切回视觉。

## 当前组成

| 功能 | 源码入口 |
|---|---|
| 控制主循环与真机薄 HAL | `drone_shadow.c` |
| 统一自主飞控核心（真机 & 3D 仿真 100% 共享，支持弱 MTF02P 降级与基地绿灯归航） | `autopilot_core.c/.h`、`target_eskf.c/.h` |
| 历史旧任务控制器（保留兼容回归） | `mission_control.c/.h`、`strike_estimator.c/.h` |
| 相对位置、高度与航向保持 | `position_hold.c/.h`、`vertical_estimator.c/.h` |
| MTF02P接收与后台采样（软辅助：支持光流/ToF 失效优雅降级与 26.5 ms 延迟） | `mtf02.c/.h`、`mtf_link.c/.h` |
| 100 Hz飞控快照与串口线程（UART4 默认 921600，全模式常驻 `0x2F31`） | `msp.c/.h`、`fc_link.c/.h` |
| 输出准入、交还保护与安全层（800×424 边界 + 75° 撞击改平） | `control_guard.c/.h`、`flight_safety.c/.h` |
| 推力/角速度映射（统一 2.05 N @ 3.5 V）、视觉策略 | `flight_control.c/.h`、`thrust_map.h`、`flight_policy.c/.h`、`policy_runtime.c/.h` |
| 后台相机采集与 NEON 单遍 RAW10/NV12 稀疏检测（红/蓝灯条 + 基地绿灯） | `camera_worker.c/.h`、`raw10.c/.h`、`vision.c/.h` |
| 相机授权、4 端点去畸变 `TargetMeasurement` 和时序权重 | `camera_model.c/.h`、`obs.c/.h`、`temporal_obs.c/.h`、`policy.h` |
| 遥测持久记录与并行预览 | `flight_recorder.c/.h`、`viewer_ipc.c/.h`、`viewer_stream.c` |

视觉推理仍为`hw110_14deg_lamp56_temporal_s55_r5`，权重来源、训练记录在`strategies/temporal_dagger/best/`，活动身份在`cfg/current-policy.json`。定点不依赖目标检测有效性，但相机初始化、模型及输出批准仍是公共运行条件。视觉算法见[视觉说明](../docs/vision.md)。

## 飞控与连接

当前飞控为Betaflight 2026.6.2 / API1.48 / BETAFPVG473，使用快照v2（全模式 50 Hz 常驻 `0x2F31`）；固件源码、补丁与重建见[固件说明](../firmware/betaflight/README.md)。UART4 `/dev/ttyS4`连接飞控默认 921600/8N1（可通过 `DRONE_FC_BAUD=115200` 兼容旧飞控 CLI 配置），UART3 `/dev/ttyS3`连接MTF02P 115200/8N1。`load_uart3.sh`与`uart3.dts`维护MTF串口启用。

接管使用AUX2，按飞控模式ID50判断；四主通道MSP掩码15，AUX由接收机控制。旧AUX4配置文件不再使用。

## 相机与批准

SC3336默认800×424 RAW10 75.00 FPS（2×横向/3×纵向抽样，99.1%纵向视场角，`VISION_Y_SCALE=1.5`，CIF `/dev/video0`，stride1024、三个mmap缓冲、曝光70、增益284、VBLANK56、行周期27.78 μs）。默认相机roll=0，上仰14°；Viewer显示旋转独立于策略坐标，不加入180°策略取反。目标板135×125 mm、灯条56 mm；训练门开口140×140 mm。硬件配置在`cfg/hardware-current.json`。

`camera_config.sh`、`prepare_camera.sh`、服务与预览共享模式/参数。优先加载`camera_model_raw10_800x424`（NV12使用对应名称），包含模式、尺寸、bench阶段及OpenCV顺序K/D；未提供标定文件时直接使用默认内参，不再设置批准文件或未标定输出拦截。标定说明见[标定说明](../docs/hardware-calibration.md)。

不要在线卸载/解绑相机驱动，也不要在运行程序占用相机时并行查询`/dev/video0`。相机在内核未成功识别、或mmap初始化失败时，控制程序可能无法运行；不得仅凭监督进程存在判断控制可用。最近一次实飞相机正常，既往偶发识别/内存映射失败的根因未完全确定。

## 状态与日志

状态`/tmp/drone-policy.status`每秒刷新，运行日志`/tmp/drone-policy.log`按1 MiB轮转，监督日志`/tmp/drone-supervisor.log`。`S99droneuart`与`policy_supervisor.sh`通过`mount_sdcard.sh`自动挂载 MicroSD 卡（兼容标准 MBR 与无 `CONFIG_EFI_PARTITION` 内核下的 GPT 分区 `losetup` 偏移挂载）至 `/mnt/sdcard`：若 MicroSD 可写，飞行日志自动写入 `/mnt/sdcard/drone-logs/drone-flight.jsonl`（单文件上限 `32 MiB`，支持 `--flight-log-bytes` 最高 32 MiB，每次重启自动按序号归档旧日志为 `flight-XXXX.jsonl` 不覆盖）；若未插卡则自动回退到 `/userdata/drone-flight.jsonl` 及 `.1`（各 384 KiB）。普通记录约10 Hz，ARM时另有约70 Hz `mission_diag`/`hold_diag`；不保存图像，断电尾部可能丢失。`/tmp/drone-policy.status`实时上报当前`flight_log_path`与`flight_log_bytes`。v12起另有`/tmp/drone-hold.jsonl`及`.1`各1 MiB，活动定点且ARM时约35 Hz，独立后台非阻塞记录位置/速度/配平、原始光流/配对距离与时间、目标/预测姿态和模式原因；有限轮转且断电丢失。v13新增`sensor=[距离mm,测距质量,光流质量,原始X,原始Y]`、`sensor_valid=[测距有效,光流有效]`与`sensor_t=[测距时刻,光流时刻]`（进程ms），与已有已采纳配对字段区分；未采纳不表示传感器原始值为零。

按`boot_id`、`pid`区分运行，不能用后续地面状态解释先前飞行。重点字段：

- `output_enabled`只表示初始化许可；`rc_output_active`/`rc_tx_count`及发送时戳才说明是否发送。
- `rc_sent_valid`标识是否曾成功发送；`sent_rc`是最后发送值，不一定是当前发送，物理通道顺序由回读映射决定。
- `autopilot_core` 撞击恢复阶段启用 `FLIGHT_SAFETY_IMPACT_ARREST`（容忍 75° 倾角主动改平、偏航角速率置零保 1S 混控余量、剧烈旋转时优先直立改平并保持 `>=0.52*mg` 推力下限兼顾防甩飞与 1S 姿态力矩），结合 SO(3) 陀螺超前补偿、冲刺 70 ms 俯仰速度超前与末段弹道抬头限幅（`af_min=-0.85 m/s²`、去除虚假 `+0.20*v_h²` 向上前馈并正中心 `rel_z->0` 瞄准，消除末段上浮偏高与飞越脱靶）、两阶段退回/前倾刹车视觉重捕（盲退阶段温和横向阻尼与保升力倾角限幅，消除撞击恢复向右上抽冲）以及锚定后 `AP_STANDOFF_ALIGN` 视觉失锁定高保持（>350 ms 锁定 `aim_altitude_m`、`>2.2 s` 自动回退 `AP_LONG_RANGE_FUNNEL` 扫描重搜）；`target_eskf` 升级为 10 维状态（含 `armor_yaw_rad`），采用中心方位 + 逆跨度精确线性化横纵基线 `(u_c, v_c, d_u, d_v)` 正交 4 端点更新消除滚动快门/横滚延迟导致的单帧深度跳变与右灯条拒收，匹配真机低速水平阻力 `0.15..0.25 s^-1` 与机动降噪 `q_ba` 防止退回污染 `b_a`，并收紧平地 `terrain_z_m` 门控与盲视 `x[2]` 靶高锚定防止越飞越高；同时通过 4 端点对称灯条高度差与距离消去宽高比在线观测靶板真实法向（防 LED 垂直晕光分叉，每次撞击膨胀 `P[9][9]` 消除无磁力计飞控航向累计漂移导致的连续打击越撞越偏）；支持 `--restrike-style conservative|pendulum`（`/oem/drone/runtime_params` 中 `restrike_style`，弱 MTF02P 时自动回退保守对准），状态文件额外上报 `restrike_style` 与 `pendulum_commits`；已移除此前 `command_invalid` 永久锁死 `handoff.released` 的危险逻辑；飞控侧通过 MSP RC 帧到期交还输入，当前补丁设为 100 ms。
- 可控测距故障转为 `position_hold_landing`，`hold_landing/hold_landed` 标识降落和近地收油完成。飞控、姿态和映射的可用条件见[定点说明](POSITION_HOLD.md)。
- `position_hold_horizontal_mode/reason`区分0回正/1位置/2短时旧速度宽限/3速度制动，`position_hold_attitude_prediction_ms`显示本周期预测跨度。`position_hold_mode/reason`、`hold_height_guard`、高度/目标/速度/推力和光流补偿用于区分完整定点、仅定高、短时预测和故障退出。
- 初始化恢复事件为`output_ready`，仅允许未ARM、接管关闭且接收机健康时完成；旧start/output0记录不能覆盖后续恢复事实。

## 自启、维护与预览

`S99droneuart`配置UART，`S99zdronepolicy`启动`policy_supervisor.sh`。监督进程在程序退出或控制循环心跳约10秒不前进时重启；兼容旧程序时回退使用图像帧号；启动准备停止厂商rkipc，确保单一相机拥有者。服务不依赖SSH连接。

在WSL项目目录操作：

```sh
.venv/bin/python -m tools.webui --port 8770
```

浏览器打开 `http://127.0.0.1:8770/`，在「真机连接与预览」选择 Viewer 或 Shadow。相机和光流标定位于视频下方的「模块任务测试」。

`fc_setup`用于独占串口检查或台架联调。

## 构建与验证

```sh
make -C onboard all test arm
```

原生回归输出`onboard/build/native/`，ARM产物输出`onboard/build/arm/`；工具链位于`.toolchains/`，可用`ARM_CC`覆盖。保留当前定点、估计器、接管、快照/时效、映射、安全层、相机并行、策略、双LED状态和记录器回归。测试里的合成扰动/测距节点是当前行为回归，不是另一套定点实现，也不等于完整实飞重放。

## 双 LED 运行状态指示（RV1103）

`led_status.c` 驱动两路板载指示灯：
- **ACT 灯（GPIO118 / `GPIO3_C6_d`）**：优先复用内核 LED 接口 `/sys/class/leds/work`（切 `trigger=none`，失败则回退 sysfs `gpio118`）。
- **USER 灯（GPIO34 / `GPIO1_A2`）**：经 `/sys/class/gpio/gpio34` 输出驱动，程序退出自动熄灭。

| 状态 | ACT (GPIO118) | USER (GPIO34) | 含义 |
|---|---|---|---|
| 启动中 / 程序未运行 | 系统活动乱闪 / 5 Hz | 灭 | Linux 或程序启动中，禁止解锁 |
| 传感/电池未就绪（`not_ready`） | 4 Hz 快闪 | 灭 | 飞控/电池电压/测距/相机未就绪，不会接管 |
| **就绪待飞（`ready_idle`）** | **1 Hz 慢闪** | **常亮** | **全部自检通过，可解锁并拨 OVERRIDE** |
| 预飞陀螺校准（`preflight_calib`） | 双闪 | 5 Hz 快闪 | 静止校准中（约 0.85 s） |
| **自主接管飞行（`active_hover`）** | **常亮** | **2 Hz 闪烁** | **正在输出自动 RC（起飞/悬停/巡航/搜索）** |
| 目标锁定/打击（`active_locked`） | 常亮 | 8 Hz 急闪 | 锁定目标对准/突击/后撤中 |
| 低电迫降/翻身（`warning_land`） | 8 Hz 急闪 | 8 Hz 反相交替闪 | `LOW_BAT_LAND` 或 `GROUND_TURTLE` |
| 故障/锁存（`fault`） | 灭 | 三连脉冲告警 | 相机故障/故障停发/交还锁存 |

`/etc/init.d/S99droneuart` 在加载 UART4/UART3 并挂载 MicroSD 后会立即后台拉起 `/oem/drone/start_policy.sh`，避开后续 `S99luckfoxconfigload` / `S99usb0config` 阻塞，使电池独立上电至 `ready_idle` 就绪时间从约 61 s 缩短至约 15 s。
