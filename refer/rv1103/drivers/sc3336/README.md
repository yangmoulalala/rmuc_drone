# SC3336 320×240 RAW10 / 120 FPS

本目录的 `sc3336-320x240-120fps.patch` 仅提取原项目 `D:\RM\program\RM_Dart_RV1103\sdk_changes\luckfox-sdk.patch` 中 SC3336 的改动，不含 MCU、设备树或内存布局实验。

SDK 基准为 `aaecc58d9366685751914373b774ec6a7d9b18db`。在对应 Luckfox SDK 上先 `git apply --check`，再应用并按目标内核配置编译模块。模式表源于该项目的 RV1106 MCU SC3336 配置；补丁沿用原驱动的许可证。

本轮实际安装的是原项目 `sdk_changes/prebuilt/sc3336-mini-current.ko`，本机测试副本为 `onboard/build/arm/sc3336-120.ko`。没有在本项目重编内核模块，不把补丁本身的存在视为重新构建验收。

- 候选模块 SHA-256：`00e639b94a53437a797c035c12cd49768f1584f056a37d19bba554aeee2538e7`。
- vermagic：`5.10.160 mod_unload ARMv7 thumb2 p2v8`。
- 2026-11-12 在当前 Mini 上实际枚举320×240模式、正常出图，7200帧 CIF 连续采集约60秒，报告120.00 FPS。
- 使用 `/dev/video0` 直采；不能直接作为 NV12 送入当前视觉算法。

安装、测试与回退见 [本轮记录](../../../../docs/camera-120fps.md)。不要在线解除绑定/卸载重载该传感器；当前 CIF 在热重载过程中出现过内核Oops，应停止服务后安装文件并重启。
## 640×480 VGA70实验候选（2026-11-13）

用户允许视觉70–90 FPS，要求先重编640×480高速候选。`sc3336-640x480-vga70-experimental.patch`是**接在现有320×240补丁之后**的增量补丁。它沿用已测320高速profile的PLL、MIPI与采样寄存器，扩大居中行窗口、横向输出窗口并设置VTS514；若原行时间不变，120×300/514≈70.039 FPS。候选现已完成下述本板有限时长采集测试，扩展读出/采样几何尚未定量标定，也不是厂家提供的VGA模式表；不能将编译结果称为已达到70 FPS。90 FPS没有实现。

构建使用官方SDK固定提交`824b817f889c2cbff1d48fcdb18ab494a68f69d1`，内核5.10.160；原始`sc3336.c` Git blob为`bea465d80d034f53e1a396b8ea57f541ac468f0a`，精确匹配原补丁的源文件。SDK仅下载kernel子树，放在忽略目录`.toolchains/luckfox-sdk-resolution/`，没有混入旧项目的MCU、内存布局或设备树改动。

在独立的官方SDK副本中，依次执行（不要对已经打补丁的副本重复执行）：

```sh
cd /path/to/luckfox-pico
# 先核对固定提交和原始驱动blob，再检查/应用两份补丁。
git apply --check /home/yang/drone/refer/rv1103/drivers/sc3336/sc3336-320x240-120fps.patch
git apply /home/yang/drone/refer/rv1103/drivers/sc3336/sc3336-320x240-120fps.patch
git apply --check /home/yang/drone/refer/rv1103/drivers/sc3336/sc3336-640x480-vga70-experimental.patch
git apply /home/yang/drone/refer/rv1103/drivers/sc3336/sc3336-640x480-vga70-experimental.patch
cd /home/yang/drone
DRONE_LUCKFOX_SDK=/path/to/luckfox-pico refer/rv1103/drivers/sc3336/build-vga70.sh
```

构建需要flex、bison、bc、OpenSSL/ELF开发包、host C编译器、Python（可用项目`.venv/bin/python`）和原ARM工具链。脚本使用`luckfox_rv1106_linux_defconfig`，产物为`onboard/build/arm/sc3336-vga70-UNTESTED.ko`，不接触板端。

已完成离线编译和ELF检查：vermagic与原模块相同（`5.10.160 mod_unload ARMv7 thumb2 p2v8`），57个未定义符号名称集合完全相同，`__this_module`大小均为384字节；原项目机载回归与308组合成/7个真实帧几何回归通过。缺少运行内核配置及匹配的vmlinux.symvers，modpost仍提示跳过完整符号检查；上述比较不构成完整ABI或加载验证。

用户授权后，已通过一次性loader重启加载候选（insmod=0且同boot_id枚举640），完成640×480 CIF RAW10实测：60秒纯采集4203帧、70.0369 FPS、零丢帧；30秒RAW转换＋检测2091帧、69.671 FPS、零丢帧，平均转换6.9933ms、检测6.6466ms、进程CPU94.920%、RSS2992KiB。内核日志未发现Oops、CIF缓冲/CSI2尺寸/ECC/CRC等错误；已取得真实640样帧。90 FPS未实现。产物名称及启动警告中的UNTESTED保留原构建状态，以保持已测模块哈希不变；它仍是实验候选。

测试结束自动重启恢复原loader/模块，当前生产应用仍是320×240约120 FPS。640测试没有包含策略、串口、状态日志或预览，CPU余量很小；场景目标部分出框，0有效识别帧，尚未验收识别收益和完整服务70 FPS。扩大窗口包含视场变化，不能将4倍输出像素等同于同视场4倍细节。后续仍需优化并适配阈值、预览协议、内参和闭环。既有640 ISP路径24.987 FPS属于另一模式。禁止在线卸载重载。详细日志、脚本、采集样帧与恢复证明在`artifacts/camera-resolution-20261113/board-test/`，结论见同目录上级`report.md`。

### 后续应用优化复测

2026-11-13同一VGA70驱动上，应用NEON转换/检测优化后，真实640隔离测试70.014FPS、CPU64.950%、零丢帧；含策略/串口/状态日志的临时完整程序约69.919FPS、CPU69.925%，RC发送与确认68.927Hz，29/29采样目标有效，零采集/通信错误。受保护输出且无预览，内参仍未标定。未更改或重编本驱动候选，优化发生在应用层；结束已恢复原320生产程序和驱动。最新证据见`artifacts/camera-resolution-20261113/optimization/report.md`，上述首版94.9%为历史结果。

### 已设为开机默认（2026-11-13）

用户随后授权持久切换，VGA70已安装到生产`/oem/usr/ko/sc3336.ko`（哈希350a946fcf598c6d36ec5aecbdd7a9baa53c7ee749b43b1bffc29af6c8747c91），配套NEON应用和640启动配置已同步；通过两次重启与预览恢复。原320整组文件及回退脚本在`/oem/drone/releases/vga70-20261113/`，证据见`artifacts/camera-resolution-20261113/default-deployment/`。640内参仍未标定，保护保持；上文“未设默认”为前一测试阶段状态。

## 宽视场角高帧率驱动（2026-12-05，移植自 `RM_Dart_RV1103`）

原 `640×480` VGA70 模式沿用 2×2 抽样并硬裁切 ROI（仅覆盖横向 55.6% / 纵向 74.7% 阵列）。`sc3336-widefov-highfps.patch` 接在 `sc3336-320x240-120fps.patch` 之后，移植 `Xiaowuya666/RM_Dart_RV1103` 的纵向抽样（`0x3215` + `Y_SPAN=(H+4)×K`）方案，导出全部 8 档模式：

| 分辨率 | 最高帧率（可调 VBLANK） | `0x3215` (V-Skip) | `Y_START..Y_END` (`Y_SPAN`) | `HTS` / `VTS` | 传感器横向 / 纵向覆盖 |
| --- | --- | --- | --- | --- | --- |
| **`800×424`（当前默认）** | **`75.00 fps`（`VBLANK=56`）** | `0x51` (3×) | `10..1293` (`1284`) | `1250` / `480` | **69.4% / 99.1%** |
| `1152×320` | `92.59 fps`（`VBLANK=124` 为 `75.075 fps`） | `0x71` (4×) | `4..1299` (`1296`) | `1350` / `360` | 100.0% / 100.0% |
| `1024×240` | `120.0 fps` | `0x91` (5×) | `46..1265` (`1220`) | `1250` / `300` | 88.9% / 94.2% |
| `1152×240` | `111.1 fps` | `0x91` (5×) | `46..1265` (`1220`) | `1350` / `300` | 100.0% / 94.2% |
| `960×300` | `100.0 fps` | `0x71` (4×) | `48..1263` (`1216`) | `1250` / `360` | 83.3% / 93.8% |
| `640×480` | `75.0 fps` | `0x31` (2×) | `168..1135` (`968`) | `1200` / `500` | 55.6% / 74.7% |
| `320×240` | `120.0 fps` | `0x31` (2×) | `408..895` (`488`) | `1250` / `300` | 27.8% / 37.0% |
| `2304×1296` | `30 / 25 fps` | 1× | 全阵列 | 原厂 | 100.0% / 100.0% |

构建脚本为 `build-widefov.sh`，产物 `onboard/build/arm/sc3336-widefov.ko`（`vermagic: 5.10.160 mod_unload ARMv7 thumb2 p2v8`，SHA-256 `8e579f7516fcbd3301e1306a6f49cd7d08a4a2b43a348601e430e9b6e209ee25`）。

2026-12-05 已安装到板端 `/oem/usr/ko/sc3336.ko` 并重启验证（原 VGA70 驱动与程序备份至 `/root/drone-widefov-backup-20261205/`）：`v4l-subdev2` 正常枚举全部 9 档，`800×424`（`0x3215=0x51` 3× 纵向抽样、`VBLANK=56`、stride 1024 B）实测 300 帧精确 75.00 FPS、`dmesg` 零 `ERR1`/Oops、`rkcif` 零错。已移除相机批准与未标定输出拦截，后续标定与仿真同步事项见根目录 `TODO`。
