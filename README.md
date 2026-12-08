# Drone：视觉引导无人机

当前源码为定点v14（含 GNC 2.1 优化）与全自主单任务高速截击状态机（`--mission`：[mission_control.c](onboard/mission_control.c) + [strike_estimator.c](onboard/strike_estimator.c)，无需飞手代飞，从起飞台全自主离台绕塔奔袭、三维 True-PN 高速撞击并在有电时定距循环复击，低电自动降落）。`s55_hold` 模式下低质量光流保持定高、航向和回正，可靠光流恢复后恢复水平控制；有稳定有效视觉目标时由s55策略导航，无目标时定点。状态与历史记录见[定点状态](onboard/POSITION_HOLD.md)，数据集中在`work/position-hold-current/`。

三个控制方案分别为主分支时序DAgger、非对称PPO和视觉惯性控制，代码/记录按方案分目录，共享仿真、时序网络和机载工具。当前`codex/visual-inertial-control`已包含`codex/asymmetric-ppo-research`的历史；main分支保存已部署s55基线方案，未提交飞控修改保留，清理结果尚未提交。

| 策略 | 代码与最佳记录 | 选模与仿真结果 |
|---|---|---|
| 非对称PPO | [strategies/asymmetric_ppo/](strategies/asymmetric_ppo/README.md) | SEL1234/n512选择seed61/iter50；测试2902/6144，47.23% |
| 视觉惯性 | [strategies/visual_inertial/](strategies/visual_inertial/README.md) | 固定27假设EKF控制器，s56/round7网络回退；六测试种子11174/12288，90.93% |
| 主分支时序DAgger | [strategies/temporal_dagger/](strategies/temporal_dagger/README.md) | 连续撞击重训 `s55_cont_r7`（1.5–15 m 留出 `hit1=95.44%` / `hit2=87.96%` / 场均 3.26 撞，近距 0.8–3 m `hit2=91.80%` / 场均 4.87 撞）；`best/` 保留原 s55/r5 基线 41.18% |

两者采用`cfg/hardware-current.json`：110 g、14° pitch相机、800×424 RAW10/70 Hz、135×125 mm 识别板（56 mm 灯条）、完整840步/12秒、fresh start。`onboard/`已集成RV1103侧MTF02P MSPv2接收（UART3 49 Hz光流/测距）与水平保持控制。

当前机载 C 权重为连续撞击重训版 s55（`hw110_14deg_lamp56_temporal_s55_cont_r7`），C权重在`onboard/policy.h`，身份见`cfg/current-policy.json`（`strategies/temporal_dagger/best/` 保留原 s55/r5 历史基线不覆盖）。当前飞控为 Betaflight 2026.6.2 / BETAFPVG473，用户已删除 iNAV 固件树，后续开发与验证以 BF 为准。固件补丁/构建入口见`firmware/betaflight/`，源码位于`work/betaflight-2026.6.2/`；100 Hz快照/70 Hz RC已部署，当前接管与定点问题及本地修复状态见[机载说明](onboard/README.md)。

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
├── tools/               统一 WebUI（webui.py / webui.html / sim_backend.py / real_backend.py）与独立预览（live_preview.py）
├── docs/                当前契约、仿真、标定与视觉文档
├── firmware/betaflight/ BF固件补丁与构建入口
├── refer/               参考资料与场地 STEP 模型
├── work/                Betaflight 源码与 RMUC2027 仿真资产（忽略）
└── .venv/、.toolchains/  本地依赖（忽略）
```

## 常用命令

在WSL的`/home/yang/drone`运行：

```sh
make -C onboard all test
.venv/bin/python -m tools.webui --port 8770
```

训练见[docs/training.md](docs/training.md)，RMUC2027三维闭环仿真见[docs/rmuc2027-sim.md](docs/rmuc2027-sim.md)，工具见[tools/README.md](tools/README.md)，机载状态/保护见[onboard/README.md](onboard/README.md)，观测/动作见[docs/policy-design.md](docs/policy-design.md)，标定见[docs/hardware-calibration.md](docs/hardware-calibration.md)。
