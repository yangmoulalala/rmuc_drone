# RMUC 2027 真实三维闭环仿真平台

本仿真平台直接基于赛场 CAD 地图 `refer/RMUC2027_V1.0.0.step`，结合 GPU 畸变相机渲染、160 万三角面 C99 BVH 精确碰撞/下视 ToF 射线检测，以及**项目实际编译的机载 C 视觉与控制代码栈**（`onboard/build/native/libfull_sim.so`），用于端到端验证当前无人机的全工作流程。

## 1. 场地实体与坐标系（自动从 STEP 提取）

`sim/rmuc2027_map.py` 使用 OpenCASCADE XCAF 解析 `refer/RMUC2027_V1.0.0.step`，将场地平移至**主地面顶面 `Z = 0.000 m`、全场中心 `(0, 0)`**（Arena Z-up 右手系，尺寸 `28.00 m × 16.00 m × 3.80 m`）：

| 实体 | STEP 节点 | Arena 中心坐标 (m) | 说明 |
|---|---|---|---|
| **起飞降落点:1** | `0_0002_ASM/起飞降落点:1` | `(+1.032, +1.032, Z_top = 1.639)` | 中心塔 `+X/+Y` 侧起飞台（`0.59×0.59 m`） |
| **起飞降落点:2** | `0_0002_ASM/起飞降落点:2` | `(-1.032, -1.033, Z_top = 1.639)` | 中心塔 `-X/-Y` 侧起飞台（`0.59×0.59 m`） |
| **+X 基地** | `_26_082500:1` | `(+11.678, 0.000, Z ∈ [0.19, 1.38])` | 正面朝 `-X` 的上层红灯装甲板位于 `(+11.458, 0.000, 1.060)` |
| **-X 基地** | `_26_082500:2` | `(-11.680, 0.000, Z ∈ [0.19, 1.38])` | 正面朝 `+X` 的上层红灯装甲板位于 `(-11.460, 0.000, 1.060)` |

默认场景为 **跨场绕塔进攻（`cross_arena_pad2_to_base_plus_x`）**：从 `起飞降落点:2` 起飞，绕过中心高塔遮挡进攻 `+X` 敌方基地（直线距离 `12.53 m`），可在 Web 控制台一键切换为同侧直视进攻（`10.48 m`）、近距基地前闭环验证（`2.8 m`）或纯自主原地起飞遮挡测试。

## 2. 可配置硬件与域随机化文件（`cfg/drone-sim-profile.json`）

所有飞机物理、电池电化学、传感器误差与安装随机化参数统一集中在 `cfg/drone-sim-profile.json`（均根据真实黑匣子 `flights-v11/v12` 与 `drone-flight.jsonl` 标定）。后续更换机架、电池、相机倾角或 MTF02P 安装位置时，只需直接修改该文件并在 Web 控制台点击 **热重载 Config**（或重新启动）：

- **机体与动力（`airframe` / `propulsion`）**：总重 `110 g`、轴距 `90 mm`、45 mm 桨、碰撞盒 `110×110×65 mm`、重心偏移 `cg_offset_m`、实测 `v11` 级别横滚/俯仰配平偏置与推力/角速度响应时间常数。
- **真实 1S 550 mAh LiHV/LiPo 电池模型（`battery`）**：基于库仑计 + 动量理论恒功率（实测悬停 `P_hover ≈ 32.5 W`、静态功耗 `0.85 A`、悬停电流 `9.5–13.5 A`、内阻 `54 mΩ` 且低电量抬升、极化 RC 恢复），满电悬停约 **~2 分钟**自然触发 `3.25 V` 低电自主迫降，并随压降实时限制最大推力。
- **传感器安装与延迟模拟（`mounting` / `sensors`）**：
  - **IMU（BMI270）**：安装欧拉角误差、零偏、实测 `20 ms` 飞控遥测延迟队列、螺旋桨振动与 `±16 g` 截断；
  - **SC3336 相机**：物理安装偏移/倾角/滚转/偏航、实测 3 帧（`~42 ms`）管线延迟队列、像素噪声、曝光变化、运动模糊与偶发丢帧；
  - **MTF02P（UART3 49 Hz）**：物理安装偏移与杆臂速度耦合（`w × r_mtf`）、倾角/偏航/比例误差、`4 counts/deg` 量化、`37 ms` 陀螺补偿滞后、测距噪声与偶发尖峰、中心塔暗区光流质量下降；
- **域随机化与安装容差（`randomization`）**：支持 `enabled` 与 `strength (0..1)` 一键开关/缩放，对质量、推力、阻力、重心、配平、电池起始 SoC/容量/内阻、相机/MTF/IMU 安装误差及风场逐局随机采样。

## 3. 仿真架构与真实闭环模块

- **地图资产管线**（`sim/rmuc2027_map.py`）：生成忽略目录 `work/rmuc2027_sim/` 下的 `rmuc2027_sim_mesh.npz`（碰撞+渲染三角面）、`rmuc2027_arena_web.glb`（25 材质合并网页 3D 模型）与 `rmuc2027_metadata.json`（地面预设出生点自动查询局部三维台面高度并保证离地净空）。
- **C99 三维 BVH 碰撞与 ToF 引擎**（`sim/arena_geom.c` → `libarena_geom.so`）：对全部 160 万三角面在 ~0.35 s 内建立 BVH，以 840 Hz 执行 `110×110×65 mm` 机体椭球碰撞/着地接触解算与 49 Hz 下视 MTF02P ToF 射线测距（完整复现起飞台边缘高度阶跃、坡道、基地顶面与倒置天花板反射）。
- **GPU SC3336 畸变相机渲染**（`sim/rmuc2027_renderer.py`）：使用 ModernGL（OpenGL 4.6 / RTX 4060 Ti）超采样针孔缓冲渲染 800×424（`VISION_Y_SCALE=1.5`）、上仰 14°、严格匹配 `cfg/hardware-current.json` 内参及 5 参数 OpenCV 径向/切向畸变与光学光晕的帧，按进攻目标自动区分敌方红灯装甲板与己方蓝灯基地，并转换为 BT.601 全范围 NV12 图像。
- **双模式真实机载 C 栈桥接**（`onboard/full_sim_bridge.c` → `libfull_sim.so`）：
  - **视觉与时序对齐**：直接调用 `vision_detect_nv12()`（支持 `0.35~10.0 m` 多尺度红灯对/双点信标检测与赛场红漆抗伪检）+ `camera_measure_target()` + `camera_sensor_to_policy_uv()`，并通过 `flight_align_ms()` 对齐相机管线与飞控姿态延迟；
  - **模式 1（`mission`，默认纯自主零飞手辅助）**：运行精简重写版单任务高速截击状态机 `mission_control.c` + 超轻量纯代数滤波 `strike_estimator.c`（MTF02P 光流/ToF 台阶免疫地板锁定 + 姿态倾角气动阻力递推 + 三维红灯靶心滤波与命中地标重锚定 + 45ms 执行器延迟前向预测）+ 三维 True-PN 比例导引与全向定距快速循环复击，直至低电自主降落；
  - **模式 2（`s55_hold`）**：直接运行 `position_hold.c`（ADRC/LESO 定点及丢目标航向重捕获）+ `flight_policy.c`（`policy.h` 时序 s55 网络）+ `flight_safety.c` + 450 ms 近距（`≤1.25 m`）`terminal_coast`。

## 4. 快速使用

在 WSL `/home/yang/drone` 下运行：

```sh
# 1. 编译机载 C 仿真库、测试与 ARM 交叉产物
make -C onboard all test arm

# 2. (如首次运行或更新 STEP 地图) 生成三维地图资产
.venv/bin/python -m sim.rmuc2027_map

# 3. 启动统一 WebUI（默认进入真机操作台，切换至「3D 仿真平台」按需启动全自主仿真）
.venv/bin/python -m tools.webui --port 8770

# 4. 单场景命令行无头纯自主测试（默认全程无人工代飞，从起飞台自主绕塔奔袭并循环复击）
.venv/bin/python -m tools.webui --headless --preset cross_arena_pad2_to_base_plus_x --duration 26
```

启动 `tools.webui` 后，在 Windows 浏览器打开终端打印的 `http://127.0.0.1:8770/`（若 WSL NAT 转发异常，使用打印的 `http://<WSL-IP>:8770/`），切换至 **「3D 仿真平台」** 并点击 **「启动 3D 仿真」** 即可实时查看：
- 左侧：Three.js 交互式 RMUC 2027 3D 场地、无人机实时姿态与飞行轨迹、下视 ToF 激光束、起飞降落点与基地目标高亮（支持自由轨道 / 跟随无人机 / 俯视 / 基地视角切换）；
- 右侧：实时 800×424 SC3336 宽视场畸变 FPV 视频流与 `onboard/vision.c`（`VISION_Y_SCALE=1.5`）识别叠加框、场景/双模式切换、AUX1 ARM / AUX2 OVERRIDE 接管开关、故障注入（翻机反乌龟、相机卡死、低电降落、侧风）与状态转移日志。
