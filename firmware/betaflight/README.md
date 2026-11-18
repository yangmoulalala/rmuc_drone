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

脚本固定源代码和配置提交，应用两个补丁，安装校验过的编译器，编译 HEX，导出间隙填充为 `0xff` 的 BIN，并测试实际固件编码器、角速度函数及串口默认复位函数。构建目录是 `onboard/build/betaflight-2026.6.2/`；源码和日志保存在忽略目录 `work/`。脚本不执行刷写。

## 本次构建产物

`onboard/build/betaflight-2026.6.2/`：

- `betaflight_2026.6.2_STM32G474_BETAFPVG473.hex`，推荐用于按地址刷写。
- `betaflight_2026.6.2_STM32G474_BETAFPVG473.bin`，420,773 字节，基地址 `0x08000000`，SHA256 `34cdcc6525a5e5b645972a88de7bdf1548f511c4502c981cf8eaf211aa5eb7a4`。
- `manifest.json`：源码/配置/补丁/工具链版本、三个产物校验值、地址和测试结果。

最终构建零警告，HEX 每条记录校验通过，HEX 与 BIN 内容一致；最后一个 Flash 字节为 `0x08066ba4`，未越过实际 512 KiB。初始 SP `0x2001fff0`，复位向量 `0x080514e5` 与本版 ELF 的 `Reset_Handler` 一致。

## 验证与当前硬件状态

机载端已适配 2026.6.x / API1.48 的版本号、状态尾部扩展和新增 `throttle_hover` 参数；非线性油门配置继续阻止自动控制。直接提取本版源码的四种角速度函数，与机载实现比较 420,420 个输入通过，同时修正了先前 KISS 曲线的比例错误。原生全套和 ARM 编译通过；PTY 串口集成测试通过约 100 Hz 快照 / 70 Hz RC（含中断、超时与恢复），这不是实机频率验收。

此前 4.5.1 定制固件刷写后飞控 MSP 无响应；最新回读仍为 `api=unavailable`。本版尚未刷入飞控，尚未实测传感器、启动状态或实机通信频率。恢复连接需要物理 BOOT/复位，或 USB DFU 接口；当前 Windows 未枚举到 STM32/DFU USB 设备。

跨 4.5.1 → 2026.6.2 不拼接旧 EEPROM。使用完整新固件并清除旧配置，从新默认配置启动；随后按需迁移 `work/betaflight-migration/fc-cli-backup.txt` 的有效 `diff all`，逐项核对新版参数和接管门禁。旧完整 Flash 备份 `work/betaflight-migration/betaflight-before.bin`（SHA256 `7aceda883122cef73b4d03a0e151631f509486a37762b6d2105ca350034ce68d`）继续保留。

`companion.patch` 是历史 4.5.1 补丁，仅用于历史复现；重建新版使用上述带版本号的两个补丁。
