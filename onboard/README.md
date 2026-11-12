# RV1103 台架部署（2026-11-12）

已安装到 Luckfox Pico Mini `/oem/drone`，开机启动受保护的 `policy` 服务。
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

策略输出需要目标连续有效 5 帧、姿态和陀螺仪更新时间不超过 250 ms、模式更新时间不超过 750 ms，且 Override 开启、飞控未进入 FAILSAFE、ANGLE/HORIZON 关闭。
未满足条件时，程序发送零角速度摇杆和最低油门。丢目标也是最低油门，**这不是悬停或自动降落**。
人工模式下飞控不采用 MSP 主通道；程序不发送 ARM 命令，AUX 数据来自接收机状态。
姿态取 MSP_ATTITUDE，角速度取 MSP_RAW_IMU 中的实际 gyro dps，再转 rad/s。

实测识别/推理约 25 FPS，RC 发送与飞控确认约 50 Hz。已将原先拥挤的 8 次突发发送改为每帧 2 次，轮流查询遥测，避免旧控制包和遥测堆积。
**没有达到原项目要求的 250 Hz。** `rc_tx_hz` 表示成功写入串口频率，`rc_ack_hz` 表示飞控确认频率；两者都不能直接证明电机内环频率。

在 WSL 项目目录执行：

```sh
python3 tools/board_ssh.py /oem/drone/status_policy.sh
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
python3 tools/board_ssh.py /oem/drone/start_policy.sh
```

状态包括 `control_state`、`fc_failsafe`、`override_active`、`angle_active`、`target_valid`、遥测年龄、发送/确认计数以及 `sent_rc`（物理输入通道顺序）。`output_enabled=1` 仅表示串口输出就绪；必须同时看 `control_state=policy_active` 才表示策略动作获准。

```sh
python3 tools/live_preview.py --port 8765 --every 2
```

浏览器打开 http://127.0.0.1:8765/。预览会暂停常驻服务，Ctrl+C 退出后恢复；相机只由一个进程占用。

## 自启与恢复

`/etc/init.d/S99droneuart` 配置 UART4；`S99zdronepolicy` 启动 `policy_supervisor.sh`。
监督进程发现运行程序退出，或状态帧号连续约 10 秒不推进时，清理并重新启动。
启动会停止厂商 rkipc、清理 V4L2 缓冲，然后用 `/dev/video12`、320×240 NV12、两个 mmap 缓冲取帧。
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

1. 遥控器 AUX4 接管/退出、接收机失联和人工夺回尚未实际切换验证；当前无接收机信号时保持 `fc_failsafe`，未绕过保护。
2. 策略假设 10 rad/s 满量程；现有 RC 转换仍是线性摇杆，iNAV 实际 profile 有 expo=80、roll/pitch rate=70、yaw rate=60，二者尚未做非线性反算和方向确认。
3. 油门→推力曲线、机重、最大推力需实测；代码仍使用 60 g、2.8 N 和固定推力效率 1，尚未实现真实加速度驱动的 k_hat 在线估计。
4. 相机安装倾角、内参和飞控坐标方向尚需标定。当前观测继承训练用 12° 相机倾角；重力/gyro 轴方向必须与策略训练坐标一致后才能使用。
5. 识别目标是实心黑板，策略训练任务是穿过 140×140 mm 门框；黑板只能用于台架识别与控制链路测试。
6. 摄像控制周期约 40 ms，训练控制周期约 33 ms；观测差分已使用实测 dt，但训练动作历史时序/总延迟和当前发送频率仍需闭环验证。

视觉算法与回归范围见 [docs/vision.md](../docs/vision.md)。

## 重建

```sh
cd onboard
make all test
make arm
```

编译产物统一输出到 `build/native/` 和 `build/arm/`。默认工具链位于项目 `.toolchains/`；`ARM_CC` 可覆盖交叉编译器路径。`fc_setup` 默认为只读检查；`--apply-aux4` 仅修改已授权的模式范围并保存，拒绝在已解锁状态修改；`--reboot` 也检查未解锁。
它必须在策略/预览停止后使用，避免多个进程同时占用 UART。
