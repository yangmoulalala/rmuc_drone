# Drone：视觉引导无人机

当前源码为定点v14，按用户要求取消“光流质量低或持续无水平反馈就降落”：保持定高、航向和回正，可靠光流恢复后恢复水平控制；测距、姿态等危险故障仍自主降落。有稳定有效视觉目标时仍由s55策略导航，无目标时定点；返回视觉不再要求地面光流也合格。质量门槛90及现有增益保留，长期无可靠光流时无法保证水平位置。板端部署状态、验证与实飞边界见[定点状态](onboard/POSITION_HOLD.md)，证据集中在`work/position-hold-current/`；约4.3 Hz俯仰抖动仍待解决。

三个控制方案分别为主分支时序DAgger、非对称PPO和视觉惯性控制，代码/记录按方案分目录，共享仿真、时序网络和机载工具。当前`codex/visual-inertial-control`已包含`codex/asymmetric-ppo-research`的历史；main分支保存已部署s55基线方案，未提交飞控修改保留，清理结果尚未提交。

| 策略 | 代码与最佳记录 | 选模与仿真结果 |
|---|---|---|
| 非对称PPO | [strategies/asymmetric_ppo/](strategies/asymmetric_ppo/README.md) | SEL1234/n512选择seed61/iter50；测试2902/6144，47.23% |
| 视觉惯性 | [strategies/visual_inertial/](strategies/visual_inertial/README.md) | 固定27假设EKF控制器，s56/round7网络回退；六测试种子11174/12288，90.93% |
| 主分支时序DAgger | [strategies/temporal_dagger/](strategies/temporal_dagger/README.md) | 当前部署s55/round5；测试2530/6144，41.18% |

两者采用`cfg/hardware-current.json`：110 g、14° pitch相机、RAW640/70 Hz、140×140 mm净开口、完整840步/12秒、fresh start。PPO未实质超过s56的47.25%，不能按测试改选seed62。视觉惯性成绩依赖合成导航速度及比力，以上均为仿真结果。`onboard/`的RV1103侧MTF02P MSPv2接收和水平保持候选已部署；UART3光流与测距各约49 Hz收数通过，已完成定点实飞，但比例/轴向仍无独立位移基准完成正式标定，抖动与异常高度退出问题见定点状态；不代表视觉惯性仿真的传感器假设已验证。

当前部署仍是主分支s55，推理检查点和训练记录统一保存在`strategies/temporal_dagger/best/`，C权重在`onboard/policy.h`，身份见`cfg/current-policy.json`。当前飞控为 Betaflight 2026.6.2 / BETAFPVG473，用户已删除 iNAV 固件树，后续开发与验证以 BF 为准。固件补丁/构建入口见`firmware/betaflight/`，源码位于`work/betaflight-2026.6.2/`；100 Hz快照/70 Hz RC已部署，当前接管与定点问题及本地修复状态见[机载说明](onboard/README.md)。

## 目录

```text
drone/
├── strategies/
│   ├── temporal_dagger/  主分支方案与s55/round5最佳记录
│   ├── asymmetric_ppo/   PPO训练、评估、测试；best/唯一选中记录
│   └── visual_inertial/  控制器、传感器仿真、评估、测试；best/固定候选及回退模型
├── train/               共享网络、时序编码、DAgger数据/拟合、统一评估
├── sim/                 动力学、相机、专家、代价和执行器
├── onboard/             RV1103机载C、服务、当前部署模型与回归样本
├── cfg/                 当前硬件、部署与研究候选身份
├── tools/               预览、标定、部署、评估、回放及回归入口
├── docs/                当前契约、标定、视觉及清理记录
├── artifacts/           有效标定、部署和飞行诊断证据（本地）
├── firmware/betaflight/ BF固件补丁与构建入口
├── refer/、figs/         参考资料与设计插图
├── work/                新实验、报告、回放和临时文件（忽略）
└── .venv/、.toolchains/  本地依赖（忽略）
```

## 常用命令

在WSL的`/home/yang/drone`运行：

```sh
make -C onboard all test
.venv/bin/python -m strategies.asymmetric_ppo.test
.venv/bin/python -m strategies.visual_inertial.test
.venv/bin/python -m strategies.asymmetric_ppo.evaluate --out work/ppo-eval-new
.venv/bin/python -m strategies.visual_inertial.evaluate --n 2048 --seeds 98765 98766 98767 98768 98769 98770 --out work/vi-eval-new.json
.venv/bin/python -m tools.replay --out work/replay.json
.venv/bin/python -m tools.check_replay --data work/replay.json
.venv/bin/python -m tools.build_replay
.venv/bin/python -m tools.build_report
python3 tools/board_ssh.py /oem/drone/status_policy.sh
python3 tools/live_preview.py --port 8765 --every 8
```

训练见[docs/training.md](docs/training.md)，工具见[tools/README.md](tools/README.md)，机载状态/保护见[onboard/README.md](onboard/README.md)，观测/动作见[docs/policy-design.md](docs/policy-design.md)，标定见[docs/hardware-calibration.md](docs/hardware-calibration.md)。

旧训练、重复checkpoint、废弃脚本和旧文档已项目外归档，位置及恢复方法见[docs/cleanup.md](docs/cleanup.md)。清理本身未连接板端；后续用户授权的v10部署结果见定点状态。
