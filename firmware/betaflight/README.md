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

## 当前接入与验证边界

机载端适配API1.48、状态扩展、throttle_hover参数和本版角速度映射；非线性油门配置继续阻止自动控制。当前接管为AUX2，主四通道掩码15、msp_override_failsafe=OFF，ARM与AUX仍由接收机控制。旧AUX4配置文件与4.5.1补丁已删除，不用于当前重建。

当前完整状态以[定点说明](../../onboard/POSITION_HOLD.md)为准：最新实飞快照约100 Hz、自动RC约70 Hz，测距参考异常300 ms后自动停发，飞控约100 ms后使用接收机通道。该交还没有提供受控降落或油门平滑过渡，最新障碍物试飞出现快速下降，不能作为安全通过。

当前源码`work/betaflight-2026.6.2/`保留，供实际编码器/快照/接管回归与重建使用；旧迁移源码、诊断构建和历史验证日志已清理。重建不会刷写或改飞控配置，刷写须另按授权和门禁处理，不拼接跨版本EEPROM。
