# Drone · RMUC 2027

全自主视觉-惯性连续打击无人机软件栈，采用单一统一机载 C 核心（`autopilot_core.c` + 10 态目标相对像素空间 ESKF `target_eskf.c`），真机 RV1103 与 RMUC 2027 3D 闭环仿真 100% 共享同一套控制与视觉代码。

## 目录结构

| 目录 | 职责 | 文档 |
|---|---|---|
| `onboard/` | RV1103 机载 C 源码、服务脚本与单元测试（`onboard/tests/`） | [机载说明](onboard/README.md) |
| `firmware/betaflight/` | Betaflight 2026.6.2 飞控补丁与构建脚本 | [固件说明](firmware/betaflight/README.md) |
| `cfg/` | 硬件几何、仿真配置与真机/仿真统一运行参数（`runtime-params.json`） | [配置说明](cfg/README.md) |
| `sim/` | RMUC 2027 STEP 场馆 BVH、GPU 畸变相机渲染与 3D 闭环仿真 | [仿真说明](docs/rmuc2027-sim.md) |
| `tools/` | 统一 WebUI（真机操作台 + 3D 仿真 + 统一参数）、压测套件与日志回放 | [工具说明](tools/README.md) |
| `docs/` | 硬件标定、视觉检测、3D 仿真专题文档与真机试飞 Bug 日记 | [标定](docs/hardware-calibration.md) · [视觉](docs/vision.md) · [试飞 Bug 日记](docs/flight-bug-journal.md) |
| `refer/` / `work/` | 场地 STEP 模型与数据手册（`refer/`）；本地日志、标定归档与构建缓存（`work/`，Git 忽略） | — |

协作与工程约束见 [AGENTS.md](AGENTS.md)，后续待办见 [TODO](TODO)。

## 常用命令

```sh
# 1. 编译原生测试、3D 仿真共享库与 RV1103 ARM 产物
make -C onboard all test arm

# 2. 启动统一 WebUI（真机操作台 + 按需 3D 仿真 + 统一参数配置）
.venv/bin/python -m tools.webui --port 8770

# 3. 运行 4 场景多随机种子 3D 闭环压测
.venv/bin/python -m tools.eval_suite --seeds 20 --workers 4 --strike-speed 1.45

# 4. 离线回放真机飞行日志
.venv/bin/python tools/replay_real_log.py work/real-flight-logs/<dir>/flight-XXXX.jsonl
```
