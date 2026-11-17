# RV1103 机载部署

## 2026-11-17 丢标修复候选（本地，尚未安装）

2026-11-17按用户要求改为新固件专用：姿态与gyro合并反馈目标100 Hz，策略与RC目标70 Hz。独立UART线程按10 ms请求，不受70 FPS相机阻塞；MSPv2 0x2F30协议v2必须回显请求编号，并提供FC时钟及两类样本年龄，允许有界流水请求。移除旧遥测轮询/回退，缺少新接口启动时拒绝输出，运行中超过60 ms没有有效新快照即保护。BETAFPVG473串口任务250 Hz、低优先级，每次每端口一条命令；保留PID/ARM/配置结构。权重、检测器、K/D及原授权不变；gyro对齐、600 ms渐入、1.2 rad/s限速、RAW/20°预测约束及500 ms回正/超时锁定继续保留。尚未刷入或实飞，板端当前仍旧版且Override=1。报告见[100/70修复报告](../artifacts/feedback-100hz-control-70hz-20261117/report.md)。


## 2026-11-16 22:17：策略方向核对与并行Viewer（当前）

用户确认Viewer rotation0画面正向，且飞控报告机体近水平；正向RAW图像的去畸变射线与训练契约同向。21:58依据错误倒装假设加入的180°策略变换已撤销，当前`CAMERA_SENSOR_ROLL_DEG=0`，`policy_uv=sensor_uv`。u相对光轴向右为正，v向上为正；机体系为FLU（前、左、上），仍做14°上仰变换。K/D、检测器、s55权重及120 ms窗口不变。Viewer默认0°、网页按钮或`--rotation 180`切换显示；显示旋转不参与策略输入。此修正不能反推更早试飞丢标的原因。

```sh
# 默认并行模式，打开和关闭均不停止策略
python3 tools/live_preview.py --port 8765 --every 8
# 只测Viewer生命周期，不做TERM/STOP恢复测试
python3 tools/test_board_runtime.py --viewer-only --out artifacts/new-viewer-check
```

策略独占相机/UART，把同帧NV12及调试字段发布到`/tmp/drone-viewer.shm`；只读relay经SSH转发。默认传320×240、电脑放大到640×480，识别保持原640×480。画面含ARM/接管/FAILSAFE/ANGLE、保护原因、几何/丢标/容错、RAW与策略uv、实际发送和建议RC、遥测帧龄及电压。`Sent R/P/T/Y`与`Plan R/P/Y/T`顺序不同。校准使用显式`--mode shadow`或未解锁时`--full-resolution`。更多见[视觉说明](../docs/vision.md#预览)。

独立`flight_recorder_worker`写`/userdata/drone-flight.jsonl`和`.1`，每份最多192 KiB；记录启动基线、ARM/接管时10 Hz采样和状态变化。含boot ID、原始几何、策略uv、丢标时长、姿态、电压和已发送RC。非阻塞提交，磁盘错误只关闭诊断；状态有`flight_recorder_active/submitted/dropped`。约1秒同步，断电可丢最后约1秒，未做断电测试；这不是图像录像，空间有限会覆盖最老记录。`/tmp`日志仍会在重启后丢失，落地后应及时取证。

最终安装22:17:05完成，未ARM/Override关闭，原相机授权保留。策略CFS nice−10、relay+10（非实时FIFO），状态`camera_sensor_roll_deg=0`、`policy_nice=-10`、recorder/viewer发布正常。真实同帧策略与RAW uv均(+0.1205,−0.3972)，native C机体FLU射线约(+0.45854,−0.04643,+0.02561)m，与独立矩阵计算一致；正向画面右侧目标得到body-y负（右）方向。

默认Viewer并行11.84秒台架6/6目标有效：相机/策略70.04 Hz、RC发送/确认69.59 Hz，零采集丢帧/通信错误；系统CPU均值94.20%、可用内存最低11076 KiB。未ARM/未接管，不是最坏场景或实飞验证。Viewer开/关同PID验证通过；27方向、256射线、原生/ARM、旋转几何、时序回归通过。

证据与边界见[`方向报告`](../artifacts/s55-policy-direction-20261116/report.md)；程序SHA256为`28dbbb0a4fd3e12a3d7da71ff4b91b039c4faf30b2cd6460d017202577ff3ee3`。本次备份回滚（先未ARM并关闭接管）：

```sh
python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261116-221653/rollback.sh
```

注意该备份恢复的是先前错误180°方向版，仅用于安装故障恢复，不能当方向正确的飞行版本。21:58并行Viewer/记录器历史安装及显示修正证据另存`artifacts/s55-target-loss-20261116-211813/`。

以下为历史改动及其安装证据；当前部署以上述记录为准。

## 2026-11-16 19:32：短时丢标窗口

针对用户报告“丢标后油门变为0”，已安装120 ms有界容错。初次获取仍需连续5帧，RAW模式还需160 ms；只有获取成功、且程序确实成功发送过有效目标下的策略动作后，丢检窗口才可生效。短时丢检期间`control_state=policy_coasting`，继续s55推理，输入仍为`valid=0`及真实丢标年龄，保留最新有效几何；不会把旧图像伪装为当前检测，也不固定或抬高油门。窗口内恢复检测不再额外等待160 ms。超过120 ms仍最低油门，恢复前重新满足初次获取条件；此改动没有解决持续离开视野，也不是悬停或自动降落。模式/ARM/FAILSAFE切换、遥测/电压/标定/几何错误均不享受容错。默认保护优先报告非视觉硬故障。

新增`target_loss_ms`（从最后有效测量处理起的毫秒，尚未见过目标为−1）、`target_coasting`及状态中的`target_loss_grace_ms=120`。19:32:45安装时未ARM/接管关闭，原相机授权保留，服务恢复运行。回归和ARM构建通过；未做新版本实际接管或飞行验证。试飞后设备已重启，当前抓取日志不含用户报告的飞行，无法判断真实丢标时长或图像原因。落地后仍建议保留板端供电并先保存日志；21:58版本另增加上述有界持久记录。

证据`artifacts/s55-target-loss-20261116-192541/`；回滚（先未ARM并关闭接管）：

```sh
python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261116-193238/rollback.sh
```

## 2026-11-16：用户授权s55相机策略输出

用户确认退出行为已通过，并明确授权已接受的RAW640模型用于s55实际策略输出；不重复相机标定。独立授权文件`cfg/camera-policy-approval-raw640-s55.txt`绑定RAW10/640×480、编译内参契约SHA和s55策略身份，通过`--camera-policy-approval`加载。当前模型仍保留`bench`来源标签；`camera_policy_approved=1`、`camera_calibrated=1`表示授权已经生效，不表示新增飞行验收。没有授权文件时仍保护，文件错误或不匹配时拒绝启动。原目标稳定性、遥测、模式、FAILSAFE、电压和动作映射检查保留。

19:06:49已部署并确认s55推理有效、授权生效、未ARM、Override关闭、服务恢复运行。相机约70 FPS，RC约69 Hz；当时0.67 V/0S且无目标，未做实际接管/电机测试。安装证据`artifacts/s55-camera-policy-approval-20261116/deployment/`；回滚命令（须先未解锁并关闭接管）：

```sh
python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261116-190641/rollback.sh
```

授权安装入口为`python3 tools/deploy_onboard.py --approve-camera-policy`；普通更新保留既有授权。部署先检查未ARM/接管关闭，停止服务后独占UART只读复核，备份程序、配置和原授权，校验相机及上传哈希，失败自动回滚。回滚会移除本次新增的授权并恢复旧版本。日志在状态变化时立即记录，增加`camera_policy_approved/armed/override_active/angle_active/fc_failsafe/sent_rc`；`proposal_rc`仍只表示建议值，`sent_rc`是映射后的物理通道顺序。

以下2026-11-15及更早章节的“bench阻止输出”描述为当时状态。当前相机授权以上述状态为准，其余建模和飞行限制仍适用。

## 当前110 g／14°时序策略接入（2026-11-15）

用户要求检测器不变，本轮未修改`vision.c/h`和`raw10.c/h`。板端当前策略为`hw110_14deg_lamp56_temporal_s55_r5`，权重精确来自`runs/hw110_14deg_lamp56_20261115_s55/candidate/policy.h`。相机射线按14°上仰旋转；当前配置与权重哈希见`cfg/current-policy.json`。新硬件标签重新采集，按SEL1234/n512选round5，正式三测试种子成功2530/6144（41.18%），属于仿真。42维原始观测经`t−2/4/8/16/32`个30 Hz周期的历史编码为142维；机载`flight_policy.c`在ARM、Override、FAILSAFE状态切换或超过250 ms时间间隔时重置两层历史。初始化质量110 g，法向/quad屏蔽、aspect固定1、k_hat固定1，保持候选观测契约。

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

以下为当前源码候选；尚未安装到板端。策略初次获取仍需连续5帧（RAW另需连续160 ms）及相机批准，取得目标并成功发出动作后，允许500 ms有界回正/阻尼恢复；超时锁定，模式会话切换才能重新获取。原电压/映射/模式保护继续生效。

新固件MSPv2 0x2F30 v2同时提供姿态和gyro，每秒100次独立查询；旧MSP_ATTITUDE/MSP_RAW_IMU回复不用于控制。有效快照年龄不得超过60 ms，姿态≤200 ms、gyro≤150 ms，模式≤750 ms；Override开启、无FAILSAFE/ANGLE冲突及当前相机批准仍是输出条件。程序不会ARM；AUX通道保持接收机读数。保护输出为中立角速度和最低油门，500 ms恢复使用模型mg/cos推力，没有高度闭环。

默认`--policy-hz 70 --rc-hz 70`，每张新图最多计算/发送一次，不补发过时动作，实际控制上限受相机和CPU影响。UART线程单独接收/请求，所有写操作通过同一互斥锁，不和主线程争读。32个gyro样本完整传给旋转对齐，100 Hz与70 Hz之间的样本不会被遗漏。状态记录`attitude_rx_hz/gyro_rx_hz/rc_tx_hz/rc_ack_hz`和请求超时、错过调度、实际最大迟到等指标，目标频率不等于实际飞控或电机带宽。

115200/8N1全双工下，100×13+70×22+慢查询约2906 B/s上行，100×45+70×6+慢回复约5120 B/s下行；100+70+10=180命令/s，低于250 Hz串口任务名义预算。该预算需要在真飞控负载下核验；100 Hz是机载反馈目标，70 Hz是外部控制目标。部署工具先要求未ARM/Override关闭，然后只读确认新版状态接口；旧固件时不会替换运行程序。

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
