# 项目协作约定

先读 [README.md](README.md)、[机载说明](onboard/README.md)、[工具说明](tools/README.md) 和 [试飞 Bug 日记](docs/flight-bug-journal.md)。

## 机载硬件与统一架构

- 当前系统仅维护单一统一机载 C 核心：`onboard/autopilot_core.c` + 10 态目标相对像素空间 ESKF `onboard/target_eskf.c`（真机 `drone_shadow.c` 与 3D 仿真 `full_sim_bridge.c` 100% 共享）。
- 飞控：Betaflight 2026.6.2 / API 1.48 / BETAFPVG473（STM32G474），UART4 `/dev/ttyS4` 默认 `921600/8N1`；反馈使用 `0x2F30` 原子快照 v2（100 Hz）与常驻 `0x2F31` 任务遥测；控制与 RC 输出 70 Hz。接管开关 AUX2（模式 ID 50），四主通道掩码 15，`msp_override_failsafe=OFF`。
- MTF02P 接 UART3 `/dev/ttyS3`（115200/8N1），光流/ToF 参数通过 `/oem/drone/mtf_calib` 加载（`alignment=8`），支持弱光流/弱 ToF 下优雅降级与基地绿灯归航。
- RV1103 实时调度分层：UART4 FC 线程 `SCHED_FIFO prio=22`、UART3 MTF 线程 `SCHED_FIFO prio=21`、70 Hz 控制主循环 `SCHED_FIFO prio=18`（`nice -10`）、视觉采集检测线程 `SCHED_OTHER prio=0`（`nice 0`）。
- 硬件参数（`cfg/hardware-current.json`）：110 g、90 mm 轴距、45 mm 桨、65 mm 厚、110 mm 碰撞外廓；SC3336 RAW10 800×424 @ 75 FPS（`VISION_Y_SCALE=1.5`）上仰 14°、光心前 25 / 左 0 / 上 20 mm，roll=0（Viewer 显示旋转独立）。目标识别板 135×125 mm，灯条 56 mm。
- 日志与存储：优先挂载 MicroSD 至 `/mnt/sdcard/drone-logs/drone-flight.jsonl`（单文件上限 32 MiB，重启按序号归档为 `flight-XXXX.jsonl` 不覆盖）；无卡时回退 `/userdata/drone-flight.jsonl`（384 KiB）。日志按 `boot_id`/`pid` 分组。
- 不在线卸载/解绑相机驱动；运行程序占用相机时不并行查询 `/dev/video0`。
- 台架调试（含连板、刷写飞控固件、部署、解锁与测试）均可直接按需执行。

## 开发与验证

- Linux 源码 LF，shell `755`、代码/文档 `644`；构建产物放 `onboard/build/`，实验/日志/备份放忽略目录 `work/`。
- 保留 `work/betaflight-2026.6.2/` 供飞控固件重建与快照回归使用，保留 `work/rmuc2027_sim/` 供 3D 仿真加载场地资产。
- 机载变更运行 `make -C onboard all test arm` 与 `git diff --check`。
- 分支及未提交修改不重置；未收到明确指示时不自动提交 commit。

### Root Cause First — 根因优先原则

解决问题时，必须优先研究导致问题现象的本质原因，而不是简单地在现有实现上不断叠加条件、补丁、特殊判断或绕过逻辑。

具体要求：

- 首先分析问题的产生机制，明确问题发生的原因和触发条件。
- 沿着完整的数据流、控制流和调用链追踪问题，不要仅根据表面现象修改代码。
- 检查现有设计、算法、状态管理、接口契约和数据处理流程是否存在根本性缺陷。
- 优先修复错误的逻辑、算法或架构设计，而不是增加额外条件来掩盖问题。
- 不得通过不断增加 if/else、阈值、过滤器、重试、延时或特殊状态来掩盖尚未查明的根本问题。
- 如果现有设计本身存在缺陷，应当考虑修正设计，而不是无限累积兼容性补丁。
- 修复后必须验证原始问题是否真正消失，并检查是否引入新的问题。

如果确实需要增加保护条件、异常处理或边界判断，必须说明其工程必要性，不能将其作为未经分析的替代修复方案。

核心要求：消除问题产生的原因，而不仅仅是让问题暂时不再出现。

### Documentation Synchronization — 文档同步原则

代码实现与工程文档必须保持一致。

每次完成代码修改、功能开发、Bug 修复或架构调整后，都必须检查相关文档是否需要更新。

具体要求：

- 修改模块功能、接口、参数或行为时，同步更新对应模块文档。
- 修改架构、数据流、通信协议或模块依赖时，同步更新架构文档。
- 修改配置项、默认参数、启动方式或构建流程时，同步更新使用说明。
- 修复 Bug 时，如果原有文档描述了错误行为或缺少重要约束，必须修正文档。
- 新增重要功能时，补充功能说明、接口定义和必要的使用示例。
- 删除或废弃功能时，清理过时的文档和引用。
- 不得让文档继续描述已经不存在的代码、接口或行为。

优先更新已有文档，不要为了每次修改而创建大量重复的 Markdown 文件。

如果经过检查确认无需更新文档，可以不修改文档，但应在最终报告中说明。

核心要求：文档应当反映当前真实实现，而不是记录一个已经过时的设计。

### Flight Bug Journal — 试飞 Bug 日记维护约定

`docs/flight-bug-journal.md` 记录真机试飞过程中发现的经典 Bug、根因链、回归测试与设计红线：

- 分析新的真机试飞异常前，必须先查阅 [docs/flight-bug-journal.md](docs/flight-bug-journal.md)，核对是否命中历史根因或违反既有设计红线。
- 每次通过真机试飞日志定位并修复新 Bug 后，**必须同步在 [docs/flight-bug-journal.md](docs/flight-bug-journal.md) 按模板追加记录**（写清日期、日志来源、现象、根因、修改文件、回归测试与设计红线）。

回答先说结论
