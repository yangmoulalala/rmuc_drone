# RV1103 台架部署（2026-11-12）

## 当前110 g／14°时序策略接入（2026-11-15）

用户要求检测器不变，本轮未修改`vision.c/h`和`raw10.c/h`。板端当前策略为`hw110_14deg_lamp56_temporal_s55_r5`，权重精确来自`onboard/policy.h`（原导出身份见`strategies/temporal_dagger/best/export/export-manifest.original.json`）。相机射线按14°上仰旋转；当前配置与权重哈希见`cfg/current-policy.json`。新硬件标签重新采集，按SEL1234/n512选round5，正式三测试种子成功2530/6144（41.18%），属于仿真。42维原始观测经`t−2/4/8/16/32`个30 Hz周期的历史编码为142维；机载`flight_policy.c`在ARM、Override、FAILSAFE状态切换或超过250 ms时间间隔时重置两层历史。初始化质量110 g，法向/quad屏蔽、aspect固定1、k_hat固定1，保持候选观测契约。

`flight_control.c`使用`thrust_map.h`将牛顿推力按实时电池电压转换为接收机油门，并把电压饱和后的牛顿归一化动作写回成功发送动作的历史；角速度历史使用离散PWM正向计算的实际命令。MSP2_INAV_ANALOG提供0.01 V电压和电池节数，数据超过1500 ms、非1S或电压不在2.5–4.5 V合理范围内时阻止策略输出。该范围仅为读数合理性检查，日志标定支持仍只有3.04–3.41 V及RC1588–1776；未测延拓保留。

程序每秒回读MSP_RC_TUNING、MSP_RC_DEADBAND和MSP2_INAV_RATE_DYNAMICS，按iNAV 10静态死区/expo整数曲线反算最接近的PWM，包含iNAV进入PID前的yaw反号。当前现场回读expo/yaw expo=80、rates=70/70/60、deadband/yaw deadband=2、rate dynamics=100/100/10/10/0/0。配置超过3秒或启用非平凡rate dynamics时阻止策略输出；不修改飞控EEPROM。源码公式和离散正向独立回归已检查，用户已报告完成拆桨物理轴向检查；真实角速度闭环响应仍无独立测量。参考源码来自`maintenance-10.x`，未取得板端短哈希`7e2d65a5`的公开源码，不能称已完成定制固件逐行匹配。

状态新增`policy_id/input_dim/valid`、`mass_kg`、`camera_tilt_deg`、`history_resets`、电池/映射状态、配置回读、`armed`和诊断`proposal_rc`。日志增加单调采集时间戳、成功RC发送时戳和处理耗时；V4L2时间戳有效且帧龄超过250 ms时拒绝输出。时间戳目前不能代替曝光到电机的完整延迟测量。RAW和NV12都要求当前模式内参，不能通过切NV12绕开标定。

已通过256组s44前向回归（最大误差1.118e-6）、MSPv2电压/配置解码、非线性映射/饱和、会话重置、70 Hz Python/C历史一致性、ARM构建，以及板端TERM退出/STOP卡死恢复、640预览退出恢复单一进程。原始部署、回滚路径和负载证据在`artifacts/onboard-adaptation-20261113/`。上述s44验证为历史记录。2026-11-15 00:30:16完成最终受保护台架部署：`hw110_14deg_lamp56_temporal_s55_r5`、`camera_tilt_deg=14.0`、`mass_kg=0.110`、`policy_valid=1`、模型加载成功。`camera_model_stage=bench`、`camera_calibrated=0`，未ARM、未接管、未飞；部署前服务停止，验证后恢复停止。回滚目录`/root/drone-camera-releases/current-policy-20261115-003011/`，证据`artifacts/hw110-14deg-lamp56-20261115/deployment-20261115-003011/`。

重建后的台架更新入口为`python3 tools/deploy_onboard.py`；它先确认Override关闭，停止服务后独占UART只读确认未ARM，保存板端原文件、核对上传哈希，失败自动回滚，不改驱动/内参/飞控配置。

已安装到 Luckfox Pico Mini `/oem/drone`，开机启动受保护的 `policy` 服务。
2026-11-13 已将SC3336 640×480 RAW10／约70 FPS设为开机默认，使用NEON优化的转换/检测；策略与RC约69 Hz。测试边界、内参配置和回退见[相机高速模式记录](../docs/camera-120fps.md)。
视觉目标为宽 135 mm、高 125 mm 黑板，两侧紫白灯条长 56 mm、竖直居中。
检测轮廓随相机 roll 旋转；外框由灯条几何推算，仍为 `quad_ok=0`，没有把估计外框伪装成真实四边姿态测量。

## AUX4 模式

| AUX4 数值 | 飞控模式 |
|---|---|
| 900 ≤ AUX4 < 1800 | ANGLE；MSP RC Override 关闭 |
| 1800 ≤ AUX4 < 2100 | MSP RC Override；ANGLE 关闭 |

已移除 AUX2 的旧 Override 绑定，ARM 与其他模式保持原样。
`msp_override_channels=15`，只覆盖四个主通道；AUX4 和 ARM 仍由接收机控制。
配置已保存 EEPROM，飞控重启后回读一致。遥控器实际切换测试按用户要求跳过。

## 输出保护与状态

策略输出需要目标连续有效 5 帧（RAW模式另需连续160 ms及当前模式内参）、姿态和陀螺仪更新时间不超过 250 ms、模式更新时间不超过 750 ms，且 Override 开启、飞控未进入 FAILSAFE、ANGLE/HORIZON 关闭。
未满足条件时，程序发送零角速度摇杆和最低油门。丢目标也是最低油门，**这不是悬停或自动降落**。
人工模式下飞控不采用 MSP 主通道；程序不发送 ARM 命令，AUX 数据来自接收机状态。
姿态取 MSP_ATTITUDE，角速度取 MSP_RAW_IMU 中的实际 gyro dps，再转 rad/s。

当前默认640×480，识别约70 FPS、策略与RC发送/确认约69 Hz。每帧完成RAW10转换、识别与推理；上一幅观测和四个历史动作仍按训练的33.3 ms物理间隔取样，丢目标年龄按时间累计。串口轮流查询遥测并定时发送，不在识别循环内阻塞等待；漏过发送时刻不补发旧动作。
默认RAW设置为`--policy-hz 70 --rc-hz 70`；参数允许推理30–120 Hz、RC 1–120 Hz，均受相机帧率限制。高于70 Hz的RC需要重新验证飞控处理预算，当前固件120 Hz测试不能稳定确认且遥测超时。115200波特率保持不变；iNAV的约100条命令/秒处理能力是瓶颈，RC之外需留出约24 Hz遥测和1 Hz回读。

**没有达到原项目要求的 250 Hz。** `rc_tx_hz` 表示成功写入串口频率，`rc_ack_hz` 表示飞控确认频率；两者都不能直接证明电机内环频率。

在 WSL 项目目录执行：

```sh
python3 tools/board_ssh.py /oem/drone/status_policy.sh
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
python3 tools/board_ssh.py /oem/drone/start_policy.sh
```

状态包括 `control_state`、`fc_failsafe`、`override_active`、`angle_active`、`target_valid`、遥测年龄、发送/确认计数以及 `sent_rc`（物理输入通道顺序）。`output_enabled=1` 仅表示串口输出就绪；必须同时看 `control_state=policy_active` 才表示策略动作获准。

```sh
python3 tools/live_preview.py --port 8765 --every 4
```

浏览器打开 http://127.0.0.1:8765/。预览会暂停常驻服务，Ctrl+C 退出后恢复；相机只由一个进程占用。

## 自启与恢复

`/etc/init.d/S99droneuart` 配置 UART4；`S99zdronepolicy` 启动 `policy_supervisor.sh`。
监督进程发现运行程序退出，或状态帧号连续约 10 秒不推进时，清理并重新启动。
启动会停止厂商rkipc，选择SC3336 640×480 / VBLANK34模式，用`/dev/video0`三个mmap缓冲取RAW10帧并转NV12。不经ISP。RAW模式内参缺失时`camera_calibrated=0`，保护逻辑拒绝策略动作，日志中的距离/动作仅供诊断。
运行日志 `/tmp/drone-policy.log` 按 1 MiB 轮转；状态 `/tmp/drone-policy.status` 每秒刷新；监督日志 `/tmp/drone-supervisor.log`。
服务不依赖 SSH 会话，重启 RV1103 后会重新启动。

## 本轮验证

- 原视觉样例、灯条拒错样例、实际 gyro 解码、动态模式编号映射和全部输出保护测试通过。
- C 策略对照 256 个 golden 输入，最大绝对误差 8.047e-7。
- 常驻进程稳定性、RC 确认计数、新鲜遥测和零通信错误检查通过。
- 主程序 TERM 退出恢复、STOP 卡死后监督恢复通过。
- 实时预览首帧、暂停服务、退出恢复单一捕获进程通过。
- 飞控 EEPROM 重启保存、RV1103 实际重启、UART4/相机/策略自启通过。

## 尚需完成的飞行适配

本轮完成的是**台架部署**，不代表可以接电机飞行。以下有实际缺口：

1. 用户已报告拆桨AUX4模式/失联检查完成；空中人工夺回、穿门后交接仍未验证。无接收机信号时保持`fc_failsafe`。
2. 已接入iNAV当前expo/rates/死区的非线性反算；用户已报告三轴物理方向正确；定制固件与参考公式的一致性及真实角速度闭环仍无独立实测。
3. 已接入110 g和日志局部电压推力逆映射；最大推力2.8 N、支持区间外延拓和执行器响应仍需实测。k_hat保持1，s44不需要在线估计特征。
4. 14°机载观测、RAW640标定投影、新标签训练和三测试种子评估已完成。`policy_hardware_matches`拒绝缺少元数据或角度/质量/相机与目标几何不匹配的权重。相机bench保护保留；41.18%仿真成绩仍以碰撞失败为主，不能作为自主飞行批准。参见[硬件标定操作手册](../docs/hardware-calibration.md)。
5. 识别目标是实心黑板，策略训练任务是穿过 140×140 mm 门框；黑板只能用于台架识别与控制链路测试。
6. 当前640相机约70 FPS，推理与RC约68 Hz；动作历史保持33.3 ms物理间隔。采集/处理/发送时戳已记录，曝光到实际控制响应的总延迟仍需同步事件测量。
7. 丢目标仍立即中立方向、最低油门；尚未建立经过实物验证的穿越后退出/交接行为，不将仿真无碰撞穿过门平面等同完整飞行任务。

视觉算法与回归范围见 [docs/vision.md](../docs/vision.md)。

## 重建

```sh
cd onboard
make all test
make arm
```

编译产物统一输出到 `build/native/` 和 `build/arm/`。默认工具链位于项目 `.toolchains/`；`ARM_CC` 可覆盖交叉编译器路径。`fc_setup` 默认为只读检查；`--apply-aux4` 仅修改已授权的模式范围并保存，拒绝在已解锁状态修改；`--reboot` 也检查未解锁。
它必须在策略/预览停止后使用，避免多个进程同时占用 UART。

## 当前640默认与回退

源码默认VISION_WIDTH/HEIGHT为640/480；真实相机使用CIF RAW10、stride1024、三个mmap缓冲、曝光70、增益284、VBLANK34。`camera_width`/`camera_height`在状态文件中报告实际编译尺寸。服务/预览共享准备脚本，厂商rkipc正常退出最多等待15秒。预览每4帧发送一次，理论约17.5FPS；桌面接收器同时识别旧320与新640的帧长度。

当前模式标定文件为`/oem/drone/camera_intrinsics_raw10_640x480`（一行fx fy cx cy，像素单位）；NV12使用`camera_intrinsics_nv12_640x480`。旧的无尺寸文件不会自动读取。没有640标定文件时保持camera_calibrated=0，不能填猜测内参放开输出。权重、目标几何和阈值沿用既有配置；穿框/飞行适配未完成。

2026-11-14新增`--camera-model PATH`和模式/尺寸匹配的`camera_model_*_640x480`，文本包含`DRONE_CAMERA_V1`版本、RAW/NV12模式、尺寸、`bench`阶段以及OpenCV顺序的K/D参数。新配置脚本优先加载模型，文件错误拒绝启动；不存在才查旧四参数文件。bench逆投影重算灯条端点与中心射线，但始终保持`camera_calibrated=0`，不能批准策略输出。用户接受当前51张图模型及棋盘/灯条距离复核结果后，22:58已完成板端台架安装。常驻服务和重开预览都确认`camera_model_loaded=1`、`camera_geometry_valid=1`及实时`camera_range_m`；加载成功不以bench的`camera_calibrated`判断。证据`artifacts/hardware-calibration/deployment-20261114-225824/`，备份/回滚在板端`/root/drone-camera-releases/camera-model-20261114-225824/`。原跨批误差和输出保护保留，详细步骤见[标定手册第4节](../docs/hardware-calibration.md#4-仅在台架安装内参并复核距离)。

原320二进制、模块、配置和启动脚本保留在板端`/oem/drone/releases/vga70-20261113/previous/`。如需回退，在WSL执行`python3 tools/board_ssh.py /oem/drone/releases/vga70-20261113/rollback.sh`，脚本恢复整组旧文件并重启；不要在线rmmod/unbind传感器。部署和两次重启/预览恢复证据见`artifacts/camera-resolution-20261113/default-deployment/`。常驻采集中不要额外打开`/dev/video0`执行格式查询，本次曾紧随该操作出现CIF缓冲告警，停止/重新启动相机服务后消失；读状态文件获取尺寸。
