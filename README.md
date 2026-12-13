# Drone · RMUC 2027

仓库按软件职责组织。`strategies/` 按研究项目保存资料，Git 分支记录版本演进。两者的数量都不能用来判断界面上有多少种任务模式。

## 目录与文档

| 范围 | 目录与职责 | 说明 |
|---|---|---|
| 机载软件 | `onboard/` 保存 C 源码、服务和测试 | [机载说明](onboard/README.md) |
| 固件 | `firmware/betaflight/` 保存补丁和构建资料 | [固件目录说明](firmware/betaflight/README.md) |
| 配置 | `cfg/` 保存硬件、运行参数和版本声明 | [配置说明](cfg/README.md) |
| 仿真 | `sim/` 保存场景和仿真环境 | [仿真说明](docs/rmuc2027-sim.md) |
| 研究 | `train/` 保存共用代码，`strategies/` 分目录保存研究代码与实验记录 | [研究文档](docs/training.md) |
| 工具 | `tools/` 包含 WebUI、日志分析及其他工具 | [工具说明](tools/README.md) |
| 参考与本地资料 | `refer/` 保存参考资料，`work/` 存放本地报告、备份和实验产物 | Git 忽略 `work/`，克隆仓库时不会带上这些文件 |

专题文档包括[数据契约](docs/policy-design.md)、[标定记录](docs/hardware-calibration.md)和[视觉文档](docs/vision.md)。协作规则见 [AGENTS.md](AGENTS.md)。

## 如何核对项目状态

- **源码版本**　用 `git status -sb` 和 `git rev-parse HEAD` 核对分支、工作区及提交。不同分支上的同名文件可能不同。
- **部署记录**　`cfg/` 描述仓库中的配置。确认设备上实际使用的版本还需要对应时间和设备的部署记录。`best/` 保存各次研究选中的历史资料。
- **阶段进展**　[早期重构草案](docs/plan-rearchitecture.md)由[统一重构计划](docs/plan-unified-rearchitecture.md)修订。[TODO](TODO) 记录阶段待办。引用计划、完成项或测评数字时，请同时核对记录日期、对应提交和原始证据。

## 研究与归档

[时序 DAgger](strategies/temporal_dagger/README.md) 和[视觉惯性](strategies/visual_inertial/README.md) 各有独立的研究记录。原首页的实验对照表和版本说明保存在提交 `55cf4fa055eb` 的 `README.md` 中。

2026-12-13 停止维护[非对称 PPO](strategies/asymmetric_ppo/README.md)。本地研究分支已归档并删除。仓库保留研究目录与冻结资料，便于核对历史结果。
