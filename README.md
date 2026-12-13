# Drone：视觉引导无人机

当前源码已完成统一飞控重构（Phase 0–3 代码合龙）、弱 MTF02P + 基地绿灯视觉归航增强，以及撞后逃逸矢量融合恢复与双风格复撞（`restrike_style`: `conservative` 稳健对准 / `pendulum` 钟摆直转）：`--mission` / 3D 仿真 `autopilot` 模式 100% 共享同一套 C 核心 [autopilot_core.c](onboard/autopilot_core.c) + 9 态目标相对像素空间 ESKF [target_eskf.c](onboard/target_eskf.c)，支持 20 m 全场自主跨场、自适应 `d_standoff(strike_speed_m_s)` 调速撞击、SO(3) 陀螺超前补偿 + 推力方向安全门控 75° 撞击逃逸改平、两阶段退回与前倾刹车视觉重捕（兼容 1–2 m 后退 / ±0.5 m 横向狭小空间及光流/ToF 失效自动回退保守模式）；[mission_control.c](onboard/mission_control.c) 与 `s55_hold` 定点模式保留用于兼容回归（[定点状态](onboard/POSITION_HOLD.md)，数据在 `work/position-hold-current/`）。实施路线与阶段进展见 [docs/plan-unified-rearchitecture.md](docs/plan-unified-rearchitecture.md)。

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
├── tools/               统一 WebUI、相机预览、传感器模块任务测试与离线诊断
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
