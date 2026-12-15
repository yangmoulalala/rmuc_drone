# BETAFPVG473 / Betaflight 2026.6.2

本次固件基于 [2026.6.2 正式版](https://github.com/betaflight/betaflight/releases/tag/2026.6.2)，不是 4.5.1。

- 主仓库提交：`e0b7bb01b17b21351057e9ead2d1ab39dd44fa16`。
- 官方板级配置提交：`3a406c5c30c20d7c3bc7dd5ed547cca961baf0a9`，`BEFH/BETAFPVG473`（不是 V2/V3）。
- MCU：STM32G474，512 KiB Flash；BMI270 和该配置中的其他传感器驱动保留。
- MSP：API 1.48，版本报文前三字节为 `26,6,2`，随后为长度前缀版本字符串。
- 编译工具链：官方要求的 Arm GNU 13.3.Rel1，GCC 13.3.1。

## 定制内容

`companion-2026.6.2.patch` 提供 `0x2F30` 快照 v2：36 字节回复、请求 ID、飞控微秒时间、姿态/陀螺年龄、三轴姿态和三轴角速度。串口任务最低 250 Hz，供机载目标 100 Hz 反馈 / 70 Hz RC 使用。保留新版上游按通道判断 MSP 接管数据时效的实现，将窗口设为本系统原有的 100 ms；并未开启接管或解锁。

G474 的 FLASH1 位于 `0x08006000`，将其容量从源码中的 496 KiB 修正为 488 KiB，确保链接器限制在实际 512 KiB Flash 末尾 `0x08080000` 以内。

`board-2026.6.2.patch` 仅改变本板默认串口分配：

| 端口 | 默认用途 | MSP 波特率 |
|---|---|---|
| USB VCP | MSP | USB |
| UART2 (PA2/PA3) | MSP，替换原 SmartAudio 默认值 | 115200 |
| UART3 (PB10/PB11) | CRSF 接收机 | — |
| UART4 (PC10/PC11) | MSP + VTX MSP / DisplayPort | 115200 |

这些是参数复位时的默认值，不会强制覆盖用户之后保存的串口配置。

## 重建

在 WSL `/home/yang/drone` 运行：

```sh
firmware/betaflight/build-2026.6.2.sh
make -C onboard all test arm
```

脚本固定源代码和配置提交，应用两个补丁，安装校验过的编译器，编译 HEX，导出间隙填充为 `0xff` 的 BIN，并测试实际固件编码器、角速度函数及串口默认复位函数。构建目录是 `onboard/build/betaflight-2026.6.2/`；源码和日志保存在忽略目录 `work/`。

## 本次构建产物

`onboard/build/betaflight-2026.6.2/`：

- `betaflight_2026.6.2_STM32G474_BETAFPVG473.hex`，推荐用于按地址刷写。
- `betaflight_2026.6.2_STM32G474_BETAFPVG473.bin`，420,773 字节，基地址 `0x08000000`，SHA256 `34cdcc6525a5e5b645972a88de7bdf1548f511c4502c981cf8eaf211aa5eb7a4`。
- `manifest.json`：源码/配置/补丁/工具链版本、三个产物校验值、地址和测试结果。

最终构建零警告，HEX 每条记录校验通过，HEX 与 BIN 内容一致；最后一个 Flash 字节为 `0x08066ba4`，未越过实际 512 KiB。初始 SP `0x2001fff0`，复位向量 `0x080514e5` 与本版 ELF 的 `Reset_Handler` 一致。

## 当前接入

机载端适配API 1.48、状态扩展、`throttle_hover`参数和本版角速度映射，并支持`0x2F30`快照v2与`0x2F31`任务遥测。接管为AUX2，主四通道掩码15、`msp_override_failsafe=OFF`。

当前源码`work/betaflight-2026.6.2/`保留，供编码器/快照回归与重建使用。刷写时可分段写入`0x08000000`与`0x08006000`以避开`0x08004000..0x08006000` EEPROM配置区。

## V2 飞控：LYIF722DUAL（STM32F722 + ICM42688P + DPS310）

V2 硬件使用 `LYIF722DUAL`（`manufacturer_id: LYI`，STM32F722 512 KiB Flash）。在无官方源码的情况下，通过实机 CLI `dump all` 与原厂 `betaflight_2026.6.1_STM32F722_LYIF722D.hex` 的 `pgRegistry` 反汇编还原完整板级配置（`board-lyif722dual-2026.6.2.patch`），并与原厂二进制逐指令校验 `pgResetFn_gyroDeviceConfig`（`GYRO_1_ALIGN=CW270_DEG`、`GYRO_2_ALIGN=CW0_DEG`）、状态 LED 与蜂鸣器极性一致。

- `companion-2026.6.2.patch` 同步扩展两项伴随协议：
  - **`0x2F31` v2（24 字节）**：在保留前 18 字节（高频加速度/撞击峰值/互锁状态）的基础上，追加 `baroAltCm (int32)`、`baroVarioCmS (int16)` 与 `0x20` (`BARO_VALID`)、`0x40` (`DIRECT_ACTIVE`)、`0x80` (`DIRECT_SUPPORTED`) 标志；机载 `onboard/msp.c` 同时兼容 v1/v2 与标准 `MSP_ALTITUDE (109)`。
  - **`0x2F32` 原生直驱角速率+推力帧（12 字节，`MSP_RESULT_NO_REPLY`，2 Mbps 下仅 105 µs）**：在 `ARMED && BOXARM && BOXMSPOVERRIDE && !failsafe && !crashFlip` 且 100 ms 新鲜窗口内，直接写入 `rcCommand[THROTTLE]`（`0..10000` 对应 `1000.0..2000.0` 浮点油门）与 `setpointRate[0..2]`（`0.1 deg/s`），完全绕过 RC smoothing、死区/指数曲线与 `ANGLE` 模式（同时驱动 `processRx` 油门活跃与 Airmode 激活），`TASK_SERIAL` 最低提速至 `1000 Hz`。
- 默认串口：`USART2` 为 MSP @ **`2000000` bps**（STM32F722 APB1 54 MHz 精确零误差分频 `BRR=27`，连接 RV1103 UART4），`UART4` 为 CRSF 接收机。
- 重建脚本：`firmware/betaflight/build-lyif722dual-2026.6.2.sh`
- 构建产物：`onboard/build/betaflight-2026.6.2/betaflight_2026.6.2_STM32F722_LYIF722DUAL.hex` 与 `.bin`（零警告，`AXIM_FLASH1` 占 79.16%）。
