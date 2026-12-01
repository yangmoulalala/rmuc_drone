# RV1103 机载程序

当前定点模式的唯一说明与实飞结论见[定点模式状态](POSITION_HOLD.md)。当前源码定点v14按用户要求将低质量光流改为尽量悬停，不因水平观测持续不足而主动降落；高度、航向和回正继续，可靠光流恢复后恢复位置反馈或速度制动。测距、姿态等危险异常的自主降落保留。接管后稳定有效目标使用s55策略，无目标定点；目标稳定恢复可独立于地面光流切回视觉，故障降落不取消。当前部署与验证见状态入口；长期无可靠光流时水平位置不可观测，约4.3 Hz抖动与真实下降/触地仍未验收。

## 当前组成

| 功能 | 源码入口 |
|---|---|
| 控制主循环与模式选择 | `drone_shadow.c` |
| 相对位置、高度与航向保持 | `position_hold.c/.h`、`vertical_estimator.c/.h` |
| MTF02P接收与后台采样 | `mtf02.c/.h`、`mtf_link.c/.h` |
| 100 Hz飞控快照与串口线程 | `msp.c/.h`、`fc_link.c/.h` |
| 输出准入、交还锁存与安全层 | `control_guard.c/.h`、`flight_safety.c/.h` |
| 推力/角速度映射、视觉策略 | `flight_control.c/.h`、`flight_policy.c/.h`、`policy_runtime.c/.h` |
| 后台相机采集与检测 | `camera_worker.c/.h`、`raw10.c/.h`、`vision.c/.h` |
| 相机授权、观测和时序权重 | `camera_model.c/.h`、`obs.c/.h`、`temporal_obs.c/.h`、`policy.h` |
| 遥测持久记录与并行预览 | `flight_recorder.c/.h`、`viewer_ipc.c/.h`、`viewer_stream.c` |

视觉推理仍为`hw110_14deg_lamp56_temporal_s55_r5`，权重来源、训练记录在`strategies/temporal_dagger/best/`，活动身份在`cfg/current-policy.json`。定点不依赖目标检测有效性，但相机初始化、模型及输出批准仍是公共运行条件。视觉算法见[视觉说明](../docs/vision.md)。

## 飞控与连接

当前飞控为Betaflight 2026.6.2 / API1.48 / BETAFPVG473，使用快照v2；固件源码、补丁与重建见[固件说明](../firmware/betaflight/README.md)。UART4 `/dev/ttyS4`连接飞控，UART3 `/dev/ttyS3`连接MTF02P，均115200/8N1。`load_uart3.sh`与`uart3.dts`维护MTF串口启用。

接管使用AUX2，按飞控模式ID50判断；四主通道MSP掩码15，AUX由接收机控制，接收机失联不强制自动控制。ARM、接管、FAILSAFE、模式冲突、新鲜快照、电压与映射门禁继续保留；程序不ARM。旧AUX4部署记录和配置文件不再使用。

## 相机与批准

SC3336默认640×480 RAW10约70 FPS，CIF `/dev/video0`，stride1024、三个mmap缓冲、曝光70、增益284、VBLANK34。默认相机roll=0，上仰14°；Viewer显示旋转独立于策略坐标，不加入180°策略取反。目标板135×125 mm、灯条56 mm；训练门开口140×140 mm。硬件配置在`cfg/hardware-current.json`。

`camera_config.sh`、`prepare_camera.sh`、服务与预览共享模式/参数。优先加载`camera_model_raw10_640x480`（NV12使用对应名称），包含模式、尺寸、bench阶段及OpenCV顺序K/D。模型批准绑定SHA256、模式、尺寸与策略ID；缺失或不匹配时拒绝输出，不通过填猜测内参放开保护。当前用户接受的bench模型与s55输出批准保留，详见[标定说明](../docs/hardware-calibration.md)。

不要在线卸载/解绑相机驱动，也不要在运行程序占用相机时并行查询`/dev/video0`。相机在内核未成功识别、或mmap初始化失败时，控制程序可能无法运行；不得仅凭监督进程存在判断控制可用。最近一次实飞相机正常，既往偶发识别/内存映射失败的根因未完全确定。

## 状态与日志

状态`/tmp/drone-policy.status`每秒刷新，运行日志`/tmp/drone-policy.log`按1 MiB轮转，监督日志`/tmp/drone-supervisor.log`。`/userdata/drone-flight.jsonl`及`.1`各384 KiB，普通记录约10 Hz，ARM时另有约70 Hz `hold_diag`；不保存图像，断电尾部可能丢失。 v12起另有`/tmp/drone-hold.jsonl`及`.1`各1 MiB，活动定点且ARM时约35 Hz，独立后台非阻塞记录位置/速度/配平、原始光流/配对距离与时间、目标/预测姿态和模式原因；有限轮转且断电丢失。没有扩大仅916 KiB的`/userdata`日志容量。v13新增`sensor=[距离mm,测距质量,光流质量,原始X,原始Y]`、`sensor_valid=[测距有效,光流有效]`与`sensor_t=[测距时刻,光流时刻]`（进程ms），与已有已采纳配对字段区分；未采纳不表示传感器原始值为零。

按`boot_id`、`pid`区分运行，不能用后续地面状态解释先前飞行。重点字段：

- `output_enabled`只表示初始化许可；`rc_output_active`/`rc_tx_count`及发送时戳才说明是否发送。
- `rc_sent_valid`标识是否曾成功发送；`sent_rc`是最后发送值，不一定是当前发送，物理通道顺序由回读映射决定。
- `rc_release_latched`表示硬阻断后的交还锁存；v9高度超时会触发它。v10可控测距故障转为`position_hold_landing`，`hold_landing/hold_landed`标识降落/近地收油完成，全程持续发送；飞控/姿态/映射不可用的硬边界仍见定点说明。
- `position_hold_horizontal_mode/reason`区分0回正/1位置/2短时旧速度宽限/3速度制动，`position_hold_attitude_prediction_ms`显示本周期预测跨度。`position_hold_mode/reason`、`hold_height_guard`、高度/目标/速度/推力和光流补偿用于区分完整定点、仅定高、短时预测和故障退出。
- 初始化恢复事件为`output_ready`，仅允许未ARM、接管关闭且接收机健康时完成；旧start/output0记录不能覆盖后续恢复事实。

## 自启、维护与预览

`S99droneuart`配置UART，`S99zdronepolicy`启动`policy_supervisor.sh`。监督进程在程序退出或控制循环心跳约10秒不前进时重启；兼容旧程序时回退使用图像帧号；启动准备停止厂商rkipc，确保单一相机拥有者。服务不依赖SSH连接。

在WSL项目目录操作：

```sh
python3 tools/board_ssh.py /oem/drone/status_policy.sh
python3 tools/live_preview.py --port 8765 --every 4
```

默认Viewer只读共享画面，浏览器为`http://127.0.0.1:8765/`。独占shadow预览使用`--mode shadow`，须通过未ARM/手动门禁接替服务，退出后恢复。不要将默认Viewer描述成暂停控制进程。

部署入口`python3 tools/deploy_onboard.py`保留未ARM/接管关闭、独占FC回读和接口/哈希核对；`fc_setup`只读检查也应在运行程序停止且确认未ARM后独占使用。文件整理不授权连接飞机、停服务、刷写、改飞控参数、ARM或拨动接管。

## 构建与验证

```sh
make -C onboard all test arm
```

原生回归输出`onboard/build/native/`，ARM产物输出`onboard/build/arm/`；工具链位于`.toolchains/`，可用`ARM_CC`覆盖。保留当前定点、估计器、接管、快照/时效、映射、安全层、相机并行、策略和记录器回归。测试里的合成扰动/测距节点是当前行为回归，不是另一套定点实现，也不等于完整实飞重放。
