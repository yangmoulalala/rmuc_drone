# 项目协作约定

先读 [README.md](README.md)、对应策略 README 和 [机载说明](onboard/README.md)。定点说明见 [POSITION_HOLD.md](onboard/POSITION_HOLD.md)。

## 机载硬件与架构

- 当前机载源码位于 `onboard/`（定点 v14 + GNC 2.1 优化、启动输出初始化 v2、控制时序 v2、任务状态机 `mission_control.c`）。
- 飞控：Betaflight 2026.6.2 / API 1.48 / BETAFPVG473（STM32G474），反馈使用 `0x2F30` 快照 v2（100 Hz）与 `0x2F31` 任务遥测；控制及 RC 输出 70 Hz。接管开关 AUX2（模式 ID 50），四主通道掩码 15，`msp_override_failsafe=OFF`。
- MTF02P 接 UART3 `/dev/ttyS3`，飞控接 UART4 `/dev/ttyS4`，均 115200/8N1。光流 scale=4、alignment=8、37 ms 陀螺窗口补偿、60 ms 速度滤波；垂直为 ToF 运动学估计。
- RV1103 实时调度分层：UART4 FC 线程 `SCHED_FIFO prio=22`、UART3 MTF 线程 `SCHED_FIFO prio=21`、70 Hz 控制主循环 `SCHED_FIFO prio=18`（`nice -10`）、视觉采集检测线程 `SCHED_OTHER prio=0`（`nice 0`）。
- 硬件参数（`cfg/hardware-current.json`）：110 g、90 mm 轴距、45 mm 桨、65 mm 厚、110 mm 碰撞方盒；SC3336 RAW10 800×424@75 FPS（3× 纵向抽样 99.1% 纵向视场 / 2× 横向抽样 69.4% 横向视场）上仰 14°、光心前 25/左 0/上 20 mm，roll=0（Viewer 显示旋转独立）。门开口 140×140 mm，识别板 135×125 mm，灯条 56 mm。
- 策略 uv 右正/上正，机体系 FLU 前/左/上。42 维观测编码为 142 维、网络 2×192 tanh。
- 日志与存储：`/tmp/drone-hold.jsonl` 及 `.1` 各 1 MiB（35 Hz）；`/userdata` 仅 916 KiB，`/userdata/drone-flight.jsonl` 及 `.1` 各 384 KiB。日志按 `boot_id`/`pid` 分组。
- 台架调试（含连板、刷写飞控固件、部署、解锁与测试）均可直接按需执行。

## 策略与目录

- 主分支时序 DAgger：`strategies/temporal_dagger/`，当前已升级为连续撞击策略 `hw110_14deg_lamp56_temporal_s55_cont_v2_r5`（`best/` 保留原 s55/round5 历史基线）；C 权重 `onboard/policy.h`，活动身份 `cfg/current-policy.json`。
- 非对称 PPO：`strategies/asymmetric_ppo/`（seed61/iter50）。
- 视觉惯性控制：`strategies/visual_inertial/`（27 假设 EKF + 重降权 Huber 更新，回退 s56/round7）。
- 每种策略 `best/` 仅保留选中记录，不覆盖既有最佳权重。
- 不在线卸载/解绑相机驱动；运行程序占用相机时不并行查询 `/dev/video0`。

## 开发与验证

- Linux 源码 LF，shell `755`、代码/文档 `644`；构建产物放 `onboard/build/`，实验/报告/备份放忽略目录 `work/`。
- 保留 `work/betaflight-2026.6.2/` 供固件重建与快照回归测试使用。
- 机载变更运行 `make -C onboard all test arm` 与 `git diff --check`。
- 策略回归运行对应策略测试。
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

回答先说结论

