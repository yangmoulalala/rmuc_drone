# RMUC 2027 全自主 20 m 跨场撞击无人机：架构深度审计与统一重构方案计划书

> **计划与阶段记录**　本文修订了[早期草案](plan-rearchitecture.md)，包含提案和阶段结论。核对进展时请区分计划、已提交的改动和有独立记录的验证结果。模块索引见[仓库首页](../README.md)。

> **文档定位**：本计划书基于对仓库代码、3D 闭环多随机种子压测与 2026-12-08 真机飞行日志（`work/real-flight-logs/drone-flight.jsonl`、`drone-hold.jsonl`，`boot_id=8b590648`）的逐行取证编写，旨在**直接交付给负责实现的 AI 工程师按 Phase 0~5 分阶段施工与验收**。
>
> **已确认的任务约束**：
> 1. **全程纯自主 20 m 跨场打击**：必须支持从起飞坪起飞、绕越中场障碍物、自主飞越 12.5~22 m 抵达敌方基地并完成连续复撞（无人工代飞接管）。
> 2. **目标撞击速度可由用户自由设定**：由于装甲板最小可靠触发速度尚未实测标定，系统必须在 WebUI / `cfg/runtime-params.json` / CLI 全链路暴露 `strike_speed_m_s`（并自动联动调整助跑距离与实时推重比安全限幅）。
> 3. **真机与仿真 100% 同源**：彻底消除 `onboard/drone_shadow.c` 与 `onboard/full_sim_bridge.c` 两份分叉实现。

---

## 0. 核心结论（Executive Conclusion）

1. **现有架构存在根本性缺陷，绝非“调参”或“多训练几轮网络”可救**：当前传统方案（`mission`）与小网络方案（`s55_hold`）在真机上都沦为“有干预的抽奖事件”，根因不在“传统 vs 神经网络”二选一，而在于 **9 处底层工程/算法契约断裂 + 真机与仿真跑着不同控制代码 + 仿真死锁单一幸运种子（`seed=42`）制造的虚假繁荣**。
2. **仿真环境确实存在严重失真**：WebUI 默认 `--seed 42` 且 Reset/切换模式均不换种子，`seed=42` 恰好抽中全批次最优动力（推力 `0.981`、满电 `96.2%`、低内阻 `67.1 mΩ`）。一旦切换 5 个普通随机种子（42~46）或注入真机级撞击冲击（`+9.5 rad/s`）与突发丢帧，仿真立刻暴露出与真机完全一致的崩溃、原地转圈死锁与偏下脱靶。
3. **对早期重构草案的评审结论**：其宏观方向（统一架构、周期吞吐公式、离线回放、Commit/Abort 门控）正确，但**包含 5 处事实误判与 1 个危险修复建议**（把朝下 ToF 误读成前向距离、把撞击后大倾角断控的因果写反、且在 `command_invalid` 时永久锁死 `handoff.released` 会导致撞后彻底放弃自救），并**漏掉了 9 个决定真机成败的真正致命 Bug**。
4. **最终重构路线——“单一共享 C 核 (`autopilot_core.c`) + 像素空间 9 态目标相对 ESKF + 显式走廊导航与自适应助跑 Commit/Abort + 可选有界末端残差网络”**：
   - **Phase 0~4**：废弃双栈分叉与端到端黑盒 `s55`（立即关闭 `cfg/runtime-params.json` 中表现最差的 `use_s55_approach: true`），建立真机/仿真 100% 同源的物理-视觉统一 C 核心，跑通 **20 m 起飞坪自主跨场 → 远距漏斗捕抓 → 自适应 Standoff 对准 → 可调速度精准撞击 → 75° 抗翻改平 → 活塞复撞**全闭环；
   - **Phase 5（可选）**：仅当统一 C 核在 20+ 随机种子仿真 ≥85%、真机 ≥80% 命中率之后，才考虑挂接**限幅 ±15% 的有界残差网络**压榨极限吞吐。

---

## 1. 现状深度取证：为什么两套方案都是“抽奖事件”

### 1.1 多随机种子与压力测试实测（打破 `seed=42` 幻觉）

在本地 3D 闭环仿真（`sim/rmuc2027_sim.py`）上对当前代码做 5 组硬件随机种子（42~46）与真机级压力测试（注入实飞记录的 `+3..+9.5 rad/s` 低头撞击冲击、`±12°` AHRS 瞬态误差、70~260 ms 突发丢帧）：

| 场景 / 模式 | `sd=42`（WebUI 默认） | `sd=43`（推力 -5.5%） | `sd=44`（电量 83.9%） | `sd=45` | `sd=46`（重 114.5 g） | 汇总装甲命中率 | 核心失效形态 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **`MISSION`（纯传统，3 m, 14 s）** | 3 中 / 2 偏 | 2 中 / 1 偏 | 0 中 / 3 偏 | 2 中 / 3 偏 | 0 中 / 2 偏 | **7/18 (38.9%)** | **10/11 脱靶为“偏下”**（横向命中率达 89%） |
| **`S55_HOLD`（纯网络，3 m, 14 s）** | **4 中 / 0 偏** | **0 中 / 4 偏** | 2 中 / 2 偏 | 2 中 / 1 偏 | **0 中 / 1 偏** | **8/16 (50.0%)** | 极端种子抽奖：推力降 5.5% 或镜头偏 1.4° 即归零 |
| **`MISSION+S55`（当前 `runtime-params.json` 默认!）** | 1 中 / 0 偏 | 0 中 / 3 偏 | 1 中 / 2 偏 | — | — | **2/7 (28.6%)** | 拼接后最差，远不如单跑任何一套 |
| **`MISSION` 跨场全流程（`cross_arena`, 22 s）** | 1 中 / 2 偏（13 s 后栽地 `Z=0.18 m`） | 2 中 / 2 偏（后半程 `-0.68 m` 偏下） | **0 中 / 0 偏（全程卡死原地转圈）** | — | — | **3/7 (42.9%)** | 1/3 局连中心塔都没飞出去；飞到的后半程严重塌陷 |
| **压测 `sd=42` + 真机级撞击与丢帧** | `MISSION`: 2 中 / 1 偏<br>`S55_HOLD`: **1 中 / 1 偏** | — | — | — | — | `S55` 从 4/4 跌至 **1/2** | 首撞后陷入 ~9 s 恢复僵局，二次严重偏下/偏侧 |

### 1.2 代码与日志中挖出的 9 个致命根因（按优先级排序）

#### 根因 1：真机与仿真运行着两套不同的逻辑（`drone_shadow.c` vs `full_sim_bridge.c` 分叉）
- **定位**：`onboard/full_sim_bridge.c:843-883` vs `onboard/drone_shadow.c:1366-1435`。
- **事实**：仿真桥 `full_sim_bridge.c` 偷偷为 `s55_hold` 包装了一套外挂状态机（目标 >2.85 m 自动步进逼近、持续偏航居中、丢目标 450 ms 后围绕攻角扫描与 360° 搜索），而真机主程序 `drone_shadow.c` **完全没有这段逻辑**。这导致仿真里斜向 +1.0 m 测试 `s55_hold` 能拿 3/3，真机上却极易丢目标失控。

#### 根因 2：真机 `s55_hold` 对飞控加速度计撞击检测完全失聪
- **定位**：`onboard/drone_shadow.c:1159,1180,1184,1288-1298`、`onboard/fc_link.c:55-58`、`onboard/full_sim_bridge.c:422`。
- **事实**：`fc_link_set_mission_mode()` 仅在 `opt.mission_mode` 分支被调用；Betaflight 模式下 `fc_link.c` 跳过旧 `MSP_ACCEL_COMMAND`，且仅当 `s->mission_enabled == 1` 时才轮询自定义撞击报文 `0x2F31`。因此真机跑 `s55_hold` 时 `msp.mission_supported == 0` 且 `msp.accel_valid == 0` 恒成立，撞击减速读数永远是 `0`！而仿真 `full_sim_bridge.c:422` 直接硬编码 `m->mission_supported = 1`，完美掩盖了真机缺陷。

#### 根因 3：`MISSION` 纵向塌陷（10/11 脱靶偏下）的三大连锁陷阱
- **定位**：`onboard/thrust_map.h:13`、`cfg/drone-sim-profile.json:34`、`onboard/strike_estimator.c:255-380`。
- **逐帧还原（`sd=46` 与 `cross_arena sd=42`）**：
  1. **推力尾部虚高 27% 且自废 14% 顶部油门**：`thrust_map.h` 把 `u=1.0` 外推到 `2.80 N`，但实测 1S 动力峰值仅 `2.05 N @ 3.5 V`。所有 >1776 µs 指令实际少出 14%~27% 推力；同时 `mission_control.c` 限幅 2.05 N 送入该映射最大仅输出 `1859 µs`，白白锁死 14% 救命油门。
  2. **基地台阶 ToF 遮蔽 + 虚高推力开环积分**：飞临基地底座（`< 0.78 m`）遮蔽 ToF 后，`strike_estimator.c` 用虚高 `t_exec`（上限 2.25 N）开环积分 `arena_z_m`。`sd=46` 实测真机已从 `0.96 m` 急坠至 `0.04 m`，估计器 `z_est` 却幻觉爬升到 `1.18 m`，控制律反而继续压低油门！退回平地后 `terrain_offset_m = +0.72 m` 卡死不归零。
  3. **完全浪费视觉俯仰角 `uv_y`**：飞机下坠到 `0.16 m` 时相机以 `uv_y = +0.66`（`+32°` 仰角）清楚看见目标在上方，但 `strike_estimator.c` 从不把 `uv_y` 融合进目标相对高度！

#### 根因 4：跨场起飞坪自动检测过于脆弱导致整场原地转圈死锁（20 m 跨场致命伤！）
- **定位**：`onboard/mission_control.c:698-710`、`onboard/strike_estimator.c:297-305`。
- **逐帧还原（`cross_arena sd=44`, 83.9% SoC）**：当前代码靠 `260 ms` 超时的 `pad_probe` 和单步 ToF 跳变 `raw_h - arena_z_m > 0.82 m` 来“猜测”自己是否从 1.64 m 高台起飞。`sd=44` 在 `t=0.40 s` 开始跨出台面，因电量略低或经过台面边缘倒角分两步跌落，`elapsed > 260 ms` 超时且单步阶跃未超 `0.82 m`，`est->pad_launched` 永远保持 `0`——飞机从 `t=0.80 s` 到 `t=22.0 s` 一直在起飞台旁 `(-1.0, -2.2)` 原地 360° 转圈，全程 0 打击！

#### 根因 5：`mission_control.c` 偏航滞后 → 侧向加速度错误耦合 Bug
- **定位**：`onboard/mission_control.c:1005-1010, 1052-1056`。
- **事实**：`bearing_err_rad` 混入了视觉偏离机头角 `direct_left`，随后 `lat_vis = r_eff * sinf(bearing_err_rad)` 直接通过 `3 * lat_vis / tgo^2` 注入垂直于“目标-飞机连线 `u`”的侧向平移加速度。**即使机身已死死压在中线上，只要机头存在 8° 偏航滞后，也会凭空造出巨大侧向假误差把飞机推偏！**

#### 根因 6：`flight_safety.c` 在 800×424 相机下残留 `640×480` 裁剪 + 60° 倾角直接返回 `-1` 断控
- **定位**：`onboard/flight_safety.c:130, 152, 178, 190-191, 206, 211`。
- **事实**：内参已改为 800×424，但安全框仍硬编码 `640×480`（砍掉右侧 20% 视场），叠加 `3.0 rad/s²` 极慢斜率与 `w *= 0.5f` 折半，导致 12 月 8 日真机日志 `boot_id=8b590648` 18/18 帧视觉跟踪全部 `safety_limited=1` 甚至反号（`t=11121 ms`: pitch `1393 → 1526`）；且撞击瞬间倾角超过 60°（`-g[2] < 0.5f`）直接 `return -1` 切断 MSP RC。此外 `L190-191` 投影循环遗漏 `continuous_strike` 限幅分支。

#### 根因 7：`s55` 时序缓冲区“30 m 毒化”与无在线辨识的脆性
- **定位**：`onboard/drone_shadow.c:914,1090`、`onboard/obs.c:36-43`、`onboard/temporal_obs.c`。
- **事实**：悬停无目标时持续向神经网络灌入 `valid=0, z_est=30.0f`，把 32 步（1.07 s）历史填满 30 m；目标在 `0.9 m` 出现瞬间差分项 `o_dot` 炸至 `-15 m/s`，毒化全部 2/4/8/16/32 步输入。且 `s55` 在 2.8 N 无饱和 `GapEnv` 中蒸馏，无在线物理辨识能力，硬件微差即崩溃。

#### 根因 8：UART4 115200 带宽饱和 + `vision.c` Pass-2 引发 30 ms CPU 卡顿
- **定位**：`onboard/fc_link.c`、`onboard/vision.c`、`onboard/raw10.c`、12 月 8 日日志 `boot_id=8b590648`。
- **事实**：
  - UART4 115200 baud 实际流量 ~9.9 KB/s（占极限 11.5 KB/s 的 **86%**），造成姿态老化 19~27 ms、陀螺老化 15~21 ms，日志阶跃 SysID 显示 `sent_rates → gyro` 增益 1:1 但总延迟高达 **~55 ms**。
  - `vision.c` 在 800×424 下只要 Pass 1 未成对且画面任意 2×2 块含红，单核 RV1103 就会执行 339 KB `memset` + 508 KB NV12 全图 Pass-2，把 `camera_work_ms` 从 11 ms 拖死到 **30 ms**、`capture_age_ms` 暴涨至 **132 ms**！

#### 根因 9：MTF02P 光流 X/Y 轴 35~48% 各向异性 + 现成像素空间 ESKF 未接入
- **定位**：`work/calibration/flow-20261207-194515/flow_calibration_result.json`、`strategies/visual_inertial/controller.py`。
- **事实**：实测标定 `scale=4.0` 下 X 轴 30 cm 积分得 28.4 cm，Y 轴仅得 **19.3 cm**（长距 20 m 航位推算直接造成 3~5 m 侧偏！），实测延迟 `26.5 ms`（代码硬编码 35~37 ms）。同时仓库 `strategies/visual_inertial/controller.py` 中已实现了一套在 4 个去畸变灯条端点像素空间工作的 ESKF + Huber + 在线 `k_hat`，却从未移植到 C 栈。

---

## 2. 早期重构草案纠偏清单

| 分类 | 内容 | 实施 AI 必须遵循的处理方式 |
| :--- | :--- | :--- |
| **继承（正确）** | 跳出传统/NN二元对立；`hardware-current.json` (2.8 N) 与 `drone-sim-profile.json` (2.05 N) 矛盾；固定 `seed=42`；周期吞吐公式 $N_{\text{hits}} \approx (T / T_{\text{cycle}}) \cdot p$；离线日志回放；显式 Commit/Abort 门控 | **全部纳入本统一方案** |
| **纠偏 1（误读传感器）** | 声称“单目测距与 ToF 差 2 倍（0.356 vs 0.723 m），单目极不准” | `mtf[3]` 是**朝下对地高度 ToF**，不是前向距！全 23 帧针孔核验单目测距比值 `0.91~1.01` 准确。**勿返工基础内参**，重点修远距 `1/px` 偏差与视觉卡顿 |
| **纠偏 2（误判误检）** | 声称 `t=6237..6580 ms` `cx` 乱跳为背景误检 | 该段 `cx` 平滑单调移动 `227→433→563→612`、深度恒定 `0.38 m`、`pair_rejected` 恒为 146（零拒检），实为**手持靶板平移测试** |
| **纠偏 3（过时报告）** | 声称“34 组批处理 0 命中；`rmuc2027_sim.py:1325` 疑似把基地误撞算成装甲命中” | 批处理 JSON 为 12 月 5 日旧代码产物；`rmuc2027_sim.py:1176-1193` 仅在 `is_armor_hit=True` 时记入 `base_hits`，计分口径无拷贝 Bug |
| **纠偏 4（因果颠倒）** | 声称 `boot_id=8b590648` `t=11121..12378 ms` 先丢目标再 `command_invalid` 致俯仰 68° 坠机 | `hold_diag` 显示 `t=11294 ms` **已物理撞上靶板**（陀螺飙至 `[+5.50,+9.54,-4.17] rad/s`），把机身打到 58.8°→68.6° 后于 `t=11378 ms` 跨过 60° 才触发 `flight_safety.c:130` 断控 |
| **纠偏 5（危险修改）** | `drone_shadow.c` 未提交改动中将 `command_invalid` 绑定 `control_handoff_allow(&handoff, 0)` | **必须回退！** 撞击弹起 >60° 时永久置位 `handoff.released=1` 会让整场自主恢复彻底锁死，必须改为 75° 内主动改平，仅倒扣持续 >300 ms 才转地面反乌龟 |
| **补齐（漏检）** | 第 1.2 节全部 9 个致命根因在早期重构草案中均未被发现 | 按本计划书第 4~6 章逐一根除 |

---

## 3. 仿真环境重构清单（消除确定性盲区与 Sim-to-Real 鸿沟）

### 3.1 为什么每次仿真现象与失败都一模一样？
`tools/webui.py:465` 默认 `--seed 42`，且 `tools/sim_backend.py:203,238` 在 `reset` 和 `reconfigure` 时原样复用 `sess.cfg.seed`。每次质量、推力、内阻、相机偏角、噪声序列逐比特相同，且 `seed=42` 恰好是全组最强硬件样本。

### 3.2 仿真必须补齐的 8 项改造（Phase 0 完成）
1. **默认真随机种子 + 可复现输入框**：WebUI 启动与每次 Reset 默认采样新 seed，界面实时显示当前抽样的 `mass / thrust_scale / soc / r_int / cam_mount / wind`；保留“锁定指定 seed”用于精准复现 Bug。
2. **新增真 20 m 全场自主预设 `cross_arena_20m_to_base_plus_x`**：现有预设最远仅 12.53 m（中心塔起飞台 `(-1.03, -1.03, 1.64)` → `+X` 基地）。在 `sim/rmuc2027_sim.py` 中新增从己方后场起飞区（如 `(-8.8, -1.2, Z_pad)` 或用户实测起飞坪坐标，距 `+X` 基地 `~20.3 m`）出发、穿越全场的标准预设，与 12.53 m 绕塔预设、3 m 近距预设并列测试。
3. **强制仿真与真机链接同一 C 核心**：`full_sim_bridge.c` 剥离全部自定义状态机与硬编码 `mission_supported=1`，改调统一 `autopilot_core.c`。
4. **真实撞击动力学与 AHRS 冲击注入**：撞击目标时按偏心距和撞击速度施加 `3~12 rad/s` 三轴随机冲击（含低头翻滚），并在撞后注入 `0.3~0.8 s` 衰减的 `±12°` AHRS 瞬态误差。
5. **启用通信延迟抖动与 Markov 突发丢帧**：真正读取 `rc_link.cmd_jitter_ms` 与 `imu.telemetry_jitter_ms` 驱动异步队列；加入两状态 Markov 视觉突发卡顿/丢帧（70~260 ms）。
6. **传感器非理想域随机化**：加入 MTF02P X/Y 独立比例误差（±15%）、中心塔暗区/无纹理区光流失效、初始起飞偏航误差（`±5°`）与 3 m 测试斜向出生（`±1.0 m`, `±25°`）。
7. **视觉渲染干扰注入**：在 `sim/rmuc2027_renderer.py` 增加赛场地面低矮干扰红灯（模拟地面机器人装甲板 `Z = 0.25~0.45 m`）、顶灯反光噪声、曝光波动与滚动快门/运动模糊。
8. **同步修正训练环境 `GapEnv`（供 Phase 5 使用）**：将 `sim/quad.py` / `sim/camera.py` 对齐 `cfg/drone-sim-profile.json` 的真实 2.05 N 上限、动态电池内阻、混控推力削减与 ~7.9 m 灯条视距。

---

## 4. 统一重构系统架构（全程 20 m 自主 + 可调撞击速度）

### 4.1 总体架构图（单一共享 C 核）

```mermaid
flowchart LR
    subgraph HAL["薄适配层 (Thin HAL — 严禁写控制逻辑!)"]
        Real["真机驱动<br/>onboard/drone_shadow.c<br/>UART4 921600 / RAW10 NEON / MTF02P"]
        Sim["3D 仿真驱动<br/>onboard/full_sim_bridge.c<br/>RMUC2027 3D Sim + 20m/12.5m/3m"]
    end

    subgraph Core["单一共享核心 onboard/autopilot_core.c (纯 C, RV1103 < 1.5 ms/tick)"]
        L1["Layer 1: 感知与几何门控<br/>单遍 NEON RAW10→红/蓝稀疏候选<br/>输出: 4去畸变端点 + t_exp + σ_px"]
        L2["Layer 2: 双模状态估计<br/>① 跨场里程计 (X/Y标定光流 + 倾角阻力 + 地形台阶免疫高度)<br/>② 9态目标相对像素空间 ESKF (x=[p_rel, v_ego, b_acc, k_hat])"]
        L3["Layer 3: 8态全流程状态机与解耦制导<br/>PREFLIGHT→TAKEOFF→TRANSIT→FUNNEL→STANDOFF<br/>→COMMIT→BALLISTIC→ARREST→RETREAT (循环)"]
        L4["Layer 4: 自适应助跑 & 升力优先分配<br/>d_standoff(strike_speed, T/W)<br/>先保 F_z 抗塌陷, 剩余推力给前倾, 2.05N真实映射"]
        L5["Layer 5: 撞击兼容安全护栏<br/>800×424 正确视场 + 75°主动改平<br/>(Phase 5 可选: ±15% 有界残差钩子)"]
    end

    Real -->|"SensorFrame"| L1
    Sim -->|"SensorFrame"| L1
    L1 --> L2 --> L3 --> L4 --> L5
    L5 -->|"ActuatorCmd"| Real
    L5 -->|"ActuatorCmd"| Sim
```

### 4.2 Layer 0：底层硬件与实时底座（4 项硬改动）
1. **UART4 提速至 `921600 baud`（最低 460800）**：修改 `firmware/betaflight/companion-2026.6.2.patch`、`onboard/msp.c`、`onboard/S99droneuart` 及飞控串口设置，串口占用率从 86% 降至 ~11%，闭环延迟直降 20~25 ms。
2. **全模式常驻 `0x2F31`**：修改 `onboard/fc_link.c:55-58`，只要连接 Betaflight 补丁固件即以 50~100 Hz 常驻轮询 `0x2F31`，持续输出 `impact_peak_g`、`forward_decel_peak_g` 与三轴比力（用于撞击检测与在线推力因子 $\hat{k}$ 辨识）。
3. **NEON 单遍融合视觉前端**：在 `onboard/raw10.c` 解包 800×424 RAW10 时，利用编译器默认开启的 `__ARM_NEON` 直接在 2×2 Bayer 像素单遍循环中提取红/蓝通道差值稀疏候选区，彻底删除 339 KB `memset` 和 508 KB NV12 全图二遍扫描（WebUI 预览 NV12 仅 10 Hz 按需生成）。硬指标：`camera_work_ms` P99 `< 5 ms`，`capture_age_ms` P99 `< 22 ms`。
4. **单一数据源硬件标定**：
   - 重新标定覆盖 `1000..2000 µs` 的真实单调推力映射（峰值对齐实测 **~2.05 N @ 3.5 V**），统一 `onboard/thrust_map.h`、`cfg/hardware-current.json`、`cfg/drone-sim-profile.json`，消除 2.80 N 幽灵上限；
   - MTF02P 引入独立 `flow_scale_x` 与 `flow_scale_y`（修正实测 35~48% 轴向各向异性），光流延迟对齐实测 `26.5 ms`。

### 4.3 Layer 1：统一感知量测结构（`TargetMeasurement`）
```c
typedef struct {
    uint8_t valid;
    uint8_t kind;            /* 0=none, 1=lamp_pair_4pt (<8m), 2=point_pair_2pt (8~14m) */
    double  t_exp_ms;        /* 行号修正后的 SC3336 卷帘快门曝光中点时间 */
    float   pts_norm[4][2];  /* 去畸变归一化相机坐标 (x/z, y/z):
                                kind==1: 左右灯条上下 4 端点; kind==2: 左右 2 质心 */
    float   center_norm[2];  /* 靶心去畸变归一化坐标 */
    float   lamp_len_px;     /* 灯条平均像素高度 */
    float   sep_px;          /* 左右灯条像素间距 */
    float   sigma_px;        /* 动态量测像素标准差 (随角速率拖影自适应放大) */
    float   score;           /* 综合几何置信度 */
} TargetMeasurement;
```
- **抗赛场误检前置门控**：
  - `kind == 1`：校验灯条平行度、高度比、以及刚体长宽比（`135 mm × 56 mm` 装甲在偏角 $|\psi| \le 55^\circ$ 内 $\text{sep}/\text{len} \in [1.2, 3.0]$）；
  - **地面机器人装甲板高度剔除**：结合飞控姿态与当前估算高度 `z_arena`，凡投影视线明显指向低空地面车辆区（`Z_proj < 0.65 m`，且不在基地末端近距内）或顶棚反光区（`Z_proj > 2.0 m`）的候选目标直接降权/剔除！

### 4.4 Layer 2：跨场里程计 + 9 态目标相对像素空间 ESKF（`onboard/target_eskf.c`）

#### (A) 跨场阶段（0 → ~14 m）：抗台阶里程计
- **预飞 1.0 s 静止陀螺零偏校准**：起飞坪上电解锁后静止校准 `gyro_bias[3]`（将 15 s 跨场偏航漂移从 4° 压至 `< 0.5°`，20 m 侧偏压至 `< 0.2 m`）。
- **地形台阶免疫高度估计**：分离“赛场绝对高度 `z_arena`”与“实时离地净空 `h_agl`”——当单帧 ToF 突变超过 $|\Delta h_{\text{ToF}} - v_z \Delta t| > 0.15\,\text{m}$ 时，更新 `terrain_z` 而**不冲击 `z_arena` 与 `v_z`**；同时 `h_agl < 0.45 m` 作为硬防撞下限随时保护机体免撞中场障碍物。
- **X/Y 独立标定光流 + 气动倾角阻力递推**：有优质光流时以 49 Hz 融合经 `flow_scale_x/y` 校正与 26.5 ms 对齐的水平速度；飞越中心塔暗区或高净空导致光流质量下降时，无缝切换至 `a = g·tan(θ) + b_a - c1·v` 递推并膨胀位置协方差，绝不把速度清零。

#### (B) 视觉锁定与打击阶段（<14 m → 撞击 → 复撞）：9 态像素空间 ESKF
借鉴 `strategies/visual_inertial/controller.py` 的数学框架，在单核 RV1103 上实现纯 C float32 的 9 态滤波器（单步 `< 0.15 ms`）：
$$\mathbf{x} = \begin{bmatrix} \mathbf{p}_{\text{rel}} \in \mathbb{R}^3,\; \mathbf{v}_{\text{ego}} \in \mathbb{R}^3,\; \mathbf{b}_a \in \mathbb{R}^2,\; \hat{k} \in \mathbb{R} \end{bmatrix}^\top$$
- $\mathbf{p}_{\text{rel}} = \mathbf{p}_{\text{target}} - \mathbf{p}_{\text{ego}}$（局部水平攻击系下目标相对机体的前/左/上 3D 向量）；
- $\mathbf{v}_{\text{ego}}$（本机 3D 速度）、$\mathbf{b}_a$（水平加速度偏置/风偏）、$\hat{k} \in [0.75, 1.25]$（在线推力效率因子，**复撞之间严禁清零或减半！**）。
- **像素重投影量测更新（彻底消灭 10/11 偏下脱靶与 `1/px` 深度偏差）**：
  $$\hat{\mathbf{u}}_i = \pi\!\left(\mathbf{R}_{b \to c}\,\mathbf{R}_{w \to b}(t_{\text{exp}})\,\big(\mathbf{p}_{\text{rel}} + \mathbf{R}_z(\psi_{\text{armor}})\,\mathbf{q}_i\big) - \mathbf{t}_{c/b}\right)$$
  - **直接锁死相对高度 $p_{\text{rel}, z}$**：视觉垂直残差直接约束“飞机比装甲板低了多少米”。即使飞越基地底座台阶导致朝下 ToF 完全失效，相对高度精度仍保持在厘米级！
  - **远近无缝过渡**：在 8~14 m 仅检测到 `kind == 2`（2 质心）时，深度方向雅可比自动极小，更新自然退化为**纯方位角更新**（结合光流平移做三角化），不产生米级深度跳变；进入 `< 7.5 m` 获取 `kind == 1`（4 端点）后，尺度与姿态信息自然收敛全 3D 相对位置。
  - **鲁棒剔除**：所有视觉更新均过 **NIS 卡方门控 + Huber 核**，瞬时误检或高速拖影自动降权/拒收。
- **在线 $\hat{k}$ 辨识**：通过 `0x2F31` 回传的垂向比力与延迟队列中的指令推力持续更新 $\hat{k}$，2~3 秒内吃掉 ±15% 电池电压跌落与电机个体差异。

---

### 4.5 Layer 3：全程 20 m 自主 8 态统一状态机（取代所有割裂旧逻辑）

```mermaid
stateDiagram-v2
    [*] --> PREFLIGHT_CALIB
    PREFLIGHT_CALIB --> TAKEOFF_CLIMB : 陀螺零偏校准完成 (0.8~1.0s)
    TAKEOFF_CLIMB --> TRANSIT_CORRIDOR : 到达安全离地高且 mission_profile=cross_arena/same_side
    TAKEOFF_CLIMB --> STANDOFF_ALIGN : local_floor 模式且视觉锁定
    TRANSIT_CORRIDOR --> LONG_RANGE_FUNNEL : 越过障碍区进入目标扇区 (或提前稳定见目标)
    LONG_RANGE_FUNNEL --> STANDOFF_ALIGN : 距离 < 3.8m 且 4端点 ESKF 锁定
    LONG_RANGE_FUNNEL --> TRANSIT_CORRIDOR : 抵达扇区末端仍未见目标(进入扇扫重寻)
    STANDOFF_ALIGN --> COMMIT_STRIKE : Commit 门控全绿 (σ/Δy/Δz/v_perp/T/W)
    COMMIT_STRIKE --> STANDOFF_ALIGN : Abort 门控触发 (r > 0.55m 偏出或电压骤跌)
    COMMIT_STRIKE --> TERMINAL_BALLISTIC : r_est <= 0.48m 进入近距盲区
    TERMINAL_BALLISTIC --> IMPACT_ARREST : 0x2F31/角速率撞击 OR 超时 0.45s
    COMMIT_STRIKE --> IMPACT_ARREST : 提前撞击触发
    IMPACT_ARREST --> RETREAT_RESET : 倾角 < 25° 且 |ω| < 2.0 rad/s
    RETREAT_RESET --> STANDOFF_ALIGN : 退至 d_standoff(v_strike) 且重获锁定
    IMPACT_ARREST --> GROUND_TURTLE : 倒扣触地 > 300ms (反乌龟自救)
    GROUND_TURTLE --> TAKEOFF_CLIMB : 翻正成功重新起飞
```

各阶段核心职责：
1. **`PREFLIGHT_CALIB`（起飞坪预校准，0.8~1.0 s）**：静止采集 BMI270 三轴陀螺零偏与起始基准航向 `launch_yaw_deg`、起始电池开路电压。
2. **`TAKEOFF_CLIMB`（确定性起飞，不再靠 260 ms 猜悬崖！）**：
   - 通过显式配置的 `mission_profile`（`cross_arena_20m` / `cross_arena_pad2` / `same_side_pad1` / `local_floor`）决定后续路径，彻底根除 `sd=44` 猜错悬崖卡死的问题。
   - 垂直平稳升至配置起飞安全净空（如离台 `0.35~0.50 m`），水平速度归零后干净切入走廊。
3. **`TRANSIT_CORRIDOR`（0 → ~12 m 自主走廊巡航）**：
   - **可配置航点表（严禁在 C 代码里硬编码 `if (x < 2.4) y = -0.95`！）**：由配置 JSON 提供最多 8 个赛场相对航点 `MissionWaypoint route_wps[8]`（含 `(x_m, y_m, z_arena_m, tol_m)`），轻松适配任意起飞坪位置（12.5 m 中心塔台或 20 m 后场起飞坪）与不同赛场绕障路线。
   - **电池友好型巡航速度 `cruise_speed_m_s`**（默认 `2.6 m/s`，范围 `1.2~3.5 m/s`）：20 m 航程耗时仅 ~8 s、耗电仅 ~10% SoC，避免 4.0 m/s 盲飙引发 1S 电池剧烈内阻压降（`sd=43` 后半程掉高的元凶！）。
   - **中场安全净空**：航路高度保持在 `1.0~1.7 m`（既避开中场矮障又处于 MTF02P 光流最佳工作高度 `< 2.0 m`），并叠加 `h_agl >= 0.45 m` 实时 ToF 硬防撞抬升。
4. **`LONG_RANGE_FUNNEL`（~12 m → ~3.5 m 宽角漏斗捕抓）**：
   - 越过中场障碍进入敌方基地视野区后，开启柔和的 **±20° 偏航正弦扫描**（SC3336 水平 FOV ~81° + ±20° 扫角 = **121° 搜索覆盖面**，在 7 m 处覆盖 **±12 m 宽度**——即便 20 m 里程计累积了 3 m 误差也必扫中基地！）。
   - 收到满足 `Z_target ∈ [0.75, 1.45] m` 高度门的 `kind == 2`（远距双点）连续 ≥4 帧后，立即锁定航向、关闭扫描，沿视线平稳拉近至 `< 3.8 m` 切换为 `kind == 1` 四端点全 3D ESKF。
5. **`STANDOFF_ALIGN`（自适应对准阵位）**：
   - 在敌方装甲正前方 **`d_standoff(strike_speed_m_s)`**、高度略低于装甲中心 `3~6 cm`（适配 14° 上仰相机光轴）悬停微调 0.25~0.45 s（复撞时退回即自然对准）。
   - **Commit 门控（全绿才出拳）**：
     - 距离 $r \in [d_{\text{standoff}} - 0.20,\; d_{\text{standoff}} + 0.60]\,\text{m}$；
     - ESKF 不确定度 $\sigma_{\text{lat}} < 0.04\,\text{m},\; \sigma_z < 0.04\,\text{m}$；
     - 侧偏 $|p_{\text{rel}, y}| < 0.055\,\text{m}$、相对高度差 $|p_{\text{rel}, z}| < 0.045\,\text{m}$、残余侧速 $|v_\perp| < 0.25\,\text{m/s}$；
     - 实时可用推重比 $\hat{k} F_{\max}(V_{\text{bat}}) / (m g) \ge 1.25$。
6. **`COMMIT_STRIKE` & `TERMINAL_BALLISTIC`（解耦精准冲刺）**：
   - **偏航与侧向彻底解耦**：偏航独立追踪 $\text{atan2}(p_{\text{rel}, y}, p_{\text{rel}, x})$；侧向加速度仅基于 ESKF 的 $p_{\text{rel}, \perp}$ 和 $v_\perp$，**严禁把机头偏航滞后角乘以 $r$ 混入侧向加速度！**
   - **Abort 门控**：在 $r > 0.55\,\text{m}$ 阶段，若预测落点偏移装甲中心 $> 0.065\,\text{m}$ 或高度落差 $> 0.06\,\text{m}$，果断中止退回 `STANDOFF_ALIGN` 重对（花 0.6 s 换高命中，远优于白撞底座损失 4 s！）。
   - **近距视觉盲区弹道前馈（$r \le 0.48\,\text{m}$）**：锁死当前 ESKF 弹道、维持前向速度与高度锁死（补偿 $\mathbf{b}_a$），不再受 `< 0.35 m` 视觉脱靶/模糊影响，超时 `0.45 s` 自动转入 `IMPACT_ARREST`。
7. **`IMPACT_ARREST` & `RETREAT_RESET`（真机级抗翻恢复与活塞复撞）**：
   - 三合一撞击检测：`0x2F31` 前向减速 $\ge 1.0\,g$ OR 总加速 $\ge 1.8\,g$ OR $|\boldsymbol{\omega}| \ge 5.0\,\text{rad/s}$ OR 盲区超时。
   - **75° 主动改平兼容**：`IMPACT_ARREST` 下安全护栏容忍倾角至 `75°`（`-g[2] >= 0.25`），高阻尼快速改平、冻结不可信光流，**绝不触发 `command_invalid` 断控或锁死 `handoff.released`**！
   - 稳态后沿记忆攻角法线平稳退至自适应 `d_standoff`（保持 $\hat{k}$ 和 $\mathbf{b}_a$ 不重置），重见灯条无缝切回 `STANDOFF_ALIGN` 连续复撞！
8. **`GROUND_TURTLE` & `LOW_BAT_LAND`（兜底生存与安全降落）**：
   - 仅在真正触地翻扣（`-g[2] < -0.35` 持续 `> 300 ms` 且角速率衰减）才切入 Betaflight CrashFlip 反乌龟，翻正后切入 `TAKEOFF_CLIMB` 继续打击（记录 `midflight_relaunch = 1`，直接转 `LONG_RANGE_FUNNEL` 寻靶而不重跑 20 m 起点走廊）；低电时平滑降落并上锁停桨。

---

### 4.6 Layer 4：可配置目标撞击速度与“升力绝对优先”推力分配

#### (A) 用户可配置撞击速度 (`strike_speed_m_s`) 与自适应助跑联动
在 `cfg/runtime-params.json`、WebUI 面板与 `AutopilotConfig` 中暴露以下一等配置参数：
- `strike_speed_m_s`：目标撞击速度，用户可调范围 **`1.0 ~ 3.2 m/s`**（默认 **`2.0 m/s`**）；
- `cruise_speed_m_s`：20 m 跨场巡航速度，范围 **`1.2 ~ 3.5 m/s`**（默认 **`2.6 m/s`**）；
- `mission_profile`：`cross_arena_20m` | `cross_arena_pad2` | `same_side_pad1` | `local_floor`；
- `route_waypoints`：可编辑航点数组 `[[x, y, z, tol], ...]`（支持 WebUI 热修改与一键切换场地红/蓝方镜像）。

**关键联动算法（确保用户调任何速度都能稳准达速）**：
1. **自适应助跑距离 `d_standoff`**：设当前电量下的安全名义前向加速度为 $a_{\text{nom}} = \text{clip}(0.55 \cdot g\sqrt{\max(0.2,\, (\hat{k} F_{\text{avail}}/mg)^2 - 1)},\; 2.2,\; 5.0)\,\text{m/s}^2$，则自动计算：
   $$d_{\text{standoff}} = \text{clip}\!\left(\frac{v_{\text{strike}}^2}{2\,a_{\text{nom}}} + 0.35\,\text{m},\; 0.85\,\text{m},\; 1.85\,\text{m}\right)$$
   - 若用户设 `1.4 m/s` → `d_standoff ≈ 0.85 m`（超短距快节奏活塞复撞）；
   - 若用户设 `2.6 m/s` → `d_standoff ≈ 1.25~1.45 m`（留足加速跑道，无需末段猛压机头）；
   - 若用户设 `3.0 m/s` → `d_standoff ≈ 1.65~1.85 m`（充分助跑达速，同时在 `< 0.55 m` 进入弹道锁死前已稳态加速完毕）。
2. **实时电量/推重比优雅降速**：若比赛后半程电池压降导致可用 $T/W$ 无法在保高度前提下达到用户设定的 `strike_speed_m_s`，分配器自动以当前 $T/W$ 允许的最大不掉高速度冲刺，并在遥测日志中标注 `speed_capped_by_tw=1` 与实际撞击速度 `impact_speed_est_m_s`，**宁可慢 0.3 m/s 命中靶心，绝不硬冲栽进装甲下方！**

#### (B) “升力绝对优先”推力分配器
1. 先计算保持相对高度 $p_{\text{rel}, z} \to 0$ 所需的垂向推力：$F_z = \text{clip}(m(g + a_{z,\text{des}})/\hat{k},\; 0.35\,mg,\; 0.96\,F_{\text{avail}})$，其中 $F_{\text{avail}} = 0.92 \cdot F_{\max}(V_{\text{bat}})$（预留 8% 混控姿态控制裕度）；
2. 剩余推力球面半径硬限定最大水平合力：$F_{\text{horiz,max}} = \sqrt{\max(0,\, F_{\text{avail}}^2 - F_z^2)}$；
3. 将 $(a_{\text{fwd}}, a_{\text{left}})$ 等比例缩放到 $F_{\text{horiz,max}} / m$ 内，再反解期望滚转/俯仰角与总推力 $F_{\text{cmd}} = \sqrt{F_z^2 + F_{\text{horiz}}^2}$，经真实标定的 2.05 N `thrust_map` 输出油门 RC。

---

### 4.7 核心 C 数据结构契约（供实现 AI 直接建文件）

新建核心头文件 `onboard/autopilot_core.h` 与 `onboard/target_eskf.h`：
```c
#define AUTOPILOT_MAX_WAYPOINTS 8

typedef enum {
    AP_PROFILE_LOCAL_FLOOR = 0,
    AP_PROFILE_SAME_SIDE_PAD1 = 1,
    AP_PROFILE_CROSS_ARENA_PAD2 = 2,
    AP_PROFILE_CROSS_ARENA_20M = 3
} AutopilotMissionProfile;

typedef struct {
    float x_m;        /* 相对起飞航向的前向距离 (m) */
    float y_m;        /* 相对起飞航向的左侧距离 (m) */
    float z_arena_m;  /* 赛场目标巡航高度 (m) */
    float tol_m;      /* 到达切换半径 (m) */
} MissionWaypoint;

typedef struct {
    AutopilotMissionProfile profile;
    float takeoff_altitude_m;      /* 离台初始安全净空 (default 0.40 m) */
    float aim_altitude_m;          /* 基地装甲名义高度 (default 1.06 m, 0=纯视觉) */
    float cruise_speed_m_s;        /* 20m 跨场巡航速度 (1.2~3.5, default 2.6 m/s) */
    float strike_speed_m_s;        /* 用户可调目标撞击速度 (1.0~3.2, default 2.0 m/s) */
    float retreat_speed_m_s;       /* 撞后撤退速度 (default 1.4 m/s) */
    float min_clearance_agl_m;     /* 跨场硬防撞最小对地净空 (default 0.45 m) */
    float impact_fwd_decel_g;      /* 前向撞击判定阈值 (default 1.0 g) */
    float low_battery_volts;       /* 低电安全降落阈值 (default 2.80 V) */
    unsigned max_turtle_attempts;  /* 最大反乌龟次数 (default 3) */
    int target_color;              /* 0=red, 1=blue */
    int residual_policy_enabled;   /* Phase 5 可选残差开关 (default 0) */
    unsigned waypoint_count;
    MissionWaypoint waypoints[AUTOPILOT_MAX_WAYPOINTS];
} AutopilotConfig;
```

---

## 5. 分阶段实施路线图与硬性验收门禁（Phase 0 ~ Phase 5）

> **实施进度总览（2026-12-09，分支 `fix/flight-safety-rearchitecture`）**
>
> | 阶段 | 状态 | 已交付代码与验证证据 |
> |---|---|---|
> | **Phase 0：仿真可信化 + 20m 基准 + 离线回放** | **已完成 [x]** | `cfg/drone-sim-profile.json`、`sim/drone_profile.py`、`sim/rmuc2027_map.py`（新增 `cross_arena_20m_to_base_plus_x` 20.29 m 预设）、`sim/rmuc2027_renderer.py`（低矮地面干扰红灯+曝光抖动）、`sim/rmuc2027_sim.py`（默认真随机种子、IMU/RC 延迟抖动队列、Markov 70–260 ms 突发视觉丢帧、3–12 rad/s 撞击角速率 + ±12° AHRS 冲击误差）、`sim/camera.py`、`sim/quad.py`、`tools/eval_suite.py`、`tools/replay_real_log.py`；已落盘 80 局基线 `work/phase0_baseline_80ep.json`（旧模式总命中 51.7%、偏下 38.6%、20 m 跨场 0%）与离线回放 `work/phase0_replay_8b590648.json`（完整复现 995 条记录与 `18/18 safety_limited` / `t=11378 command_invalid`）。 |
> | **Phase 1：底层零瓶颈 + 单源标定 + 安全修复** | **软件、921600 桌面验收与 MTF02P 标定已完成 [x] / 台架推力复核可选** | UART4（物理连 FC UART2 `serial 1`）升级 921600（`onboard/msp.h/.c`、`S99droneuart`，支持 `DRONE_FC_BAUD` 覆盖）；`fc_link.c` 全模式 50 Hz 常驻 `0x2F31`；统一 2.05 N @ 3.5 V 单源推力模型（`thrust_map.h`、`flight_control.h`、`cfg/hardware-current.json`）；MTF02P 独立 X/Y 尺度 + 延迟配置（`mtf02.h/.c`、`mtf_link.h/.c`、`camera_config.sh`）；NEON 单遍 `vision_detect_raw10_into()`（预览同遍输出零重复转换 + 按行归约消 NEON 停顿）+ 稀疏 Pass-2 + `camera_build_target_measurement()`；修复 `flight_safety.c` `800×424` 边界、连续冲刺投影与 `75°` `FLIGHT_SAFETY_IMPACT_ARREST`；回退 `drone_shadow.c` 危险 `command_invalid -> handoff.released` 永久锁死；`cfg/runtime-params.json` 默认关闭 `use_s55_approach`。**2026-12-09 真机桌面通电实测（921600，10 s 连续采样）**：`BTFL 26.6.2 / G474` `msp_replies=2057` / `msp_errors=0`、`snapshot_rtt_ms=1~3 ms`（中位 `2 ms`，较 115200 的 8 ms 提速 4×）、`attitude_rx_hz=100.01 Hz`、`snapshot_gyro_age_us=182 μs`、`mission_supported=1`（`0x2F31` 常驻正常）、`mtf_valid=1`（0 校验错）、`fps=74.86`、`control_hz=70.04 Hz`（`control_missed=0`、`control_processing_ms=0.76 ms`）、`frame_processing_ms` 中位 `10.45 ms`（`vision_detection_ms=0.103 ms`）、`capture_age_ms` 中位 `33.98 ms`。**2026-12-09 真机 MTF02P 标定已落地并生效（`/oem/drone/mtf_calib`）**：`align=8 (CW270_FLIP)`、`rot=+0.059°`、`scale=2.92442`（替代旧 `4.00000`，消除 `-32.26%` 低估，100 cm 平移 `[dx=-1.51, dy=-99.99 cm]` 误差 0%）、`delay=30.50 ms`（陀螺补偿残差 `0.4784 -> 0.3544 rad/s`，`R²=0.9485`）、11 s 静态速度噪底 `0.0307 m/s` / 漂移 `4.31 cm` / ToF σ `1.5 mm`；已验证 `drone_shadow` 重启加载生效。 |
> | **Phase 2：抗台阶里程计 + 9 态像素空间 ESKF** | **已完成 [x]** | 新增 `onboard/target_eskf.h/.c`、`onboard/tests/test_target_eskf.c`：0.85 s 静态陀螺零偏校准、基于原始 ToF 单拍跳变增量的台阶免疫 `z_arena/h_agl/terrain_z` 分离、9 态 float32 ESKF（4 端点/2 质心 Joseph 标量更新、NIS/Huber 门控、地面车辆高度剔除、`0x2F31` 在线 `k_hat` 且撞后不清零、`target_eskf_on_impact` 重锚定）。`test_target_eskf` 通过（台阶+2× 测距毒化下 `err=(0,0,0)`、`k_hat=0.881 vs 0.880`、主机单步 0.0021 ms）。 |
> | **Phase 3：单一共享核心 `autopilot_core.c` 合龙** | **已完成 [x]** | 新增 `onboard/autopilot_core.h/.c`、`onboard/tests/test_autopilot_core.c`；`full_sim_bridge.c` 与 `drone_shadow.c` 均已重构为 100% 共享 `camera_build_target_measurement()` -> `autopilot_core_step()` -> `flight_map_action()` 的薄 HAL；`camera_config.sh`、`tools/real_backend.py`、`tools/sim_backend.py`、`tools/webui.html` 已暴露 `strike_speed_m_s`、`cruise_speed_m_s`、`mission_profile`、`route_waypoints`（含红/蓝 Y 镜像）、随机种子锁定与 ESKF 遥测；`make -C onboard all test arm`（x86 + ARMv7 `-Wall -Wextra -Werror`）与 `git diff --check` 全通。**多速闭环压测结果（vs Phase 0 基线 51.7% / 偏下 38.6% / 20m 0%）**：① **`2.0 m/s` 80 局全压测**（`work/phase3_eval_80ep_v20.json`）：总撞击命中率 **80.3%（106/132）**、翻机率 **0.0%（0/80）**、偏下占比 **7.6%**、撞击均速 **1.834 m/s（偏差 -0.166 m/s）**，其中 3m 正对局命中 **85.0%**（撞击 80.0%、`abs_dy_p95=5.4 cm`）、3m 斜向撞击 **81.1%**、12.5m Pad2 撞击 **75.9%**、**20m 跨场撞击 83.9%（26/31）**；② **`1.5 m/s` 20 局**（`work/phase3_eval_20ep_v15.json`）：总撞击命中 **88.5%（23/26）**、偏下 **0.0%**、翻机 **0.0%**、均速 **1.627 m/s（+0.127）**、20m 跨场 **100%（8/8）**；③ **`2.6 m/s` 20 局**（`work/phase3_eval_20ep_v26.json`）：总撞击命中 **82.9%（29/35）**、偏下 **0.0%**、翻机 **0.0%**、均速 **2.341 m/s（-0.259）**、3m 斜向 **100%（9/9，`7.2 hits/min`，`abs_dz_p95=1.3 cm`）**、20m 跨场 **88.9%（8/9）**。注：80 局中仅 3 个极低推重比随机种子（`seed=100/106/117`，悬停 `T/W≈1.08–1.09`）在 20 m 跨场中出现未抵达，其余健康电量种子全线通过。 |
> | **Phase 4：真机 5 级渐进试飞与触发速度标定** | **Level 1 / Level 2 / Level 3 均已完成 [x]；可随时进入 Level 4（连续活塞复撞）[ ]** | 已补齐机载分级安全门控（`autopilot_core.h/.c` `flight_test_level`：`level1_hover` / `level2_standoff` / `level3_single` / `full`）、地面验收工具 `tools/phase4_flight_test.py`、WebUI 真机操作台快捷撞击速度与门控卡片（`tools/webui.html` 双向联动 `cfg/runtime-params.json` 与 `/oem/drone/runtime_params`）、MicroSD 卡自动挂载（`mount_sdcard.sh`，GPT 优先 `losetup` + `ext4 commit=1` + `32 MiB` 非覆盖归档）、`S99droneuart` 早启动与双 LED 状态指示（`led_status.h/.c`：ACT GPIO118 + USER GPIO34）。**① Level 1 完成**（`level1_20261209_194048.jsonl`：29.4 s 悬停、高度 P95 = 3.5 cm、水平 P50 = 8.1 cm / P95 = 15.1 cm、`k_hat = 0.933`）。**② Level 2 完成**（`level2_20261209_204543.jsonl`：50.4 s、0.23 s 锁靶、25 s 稳态横向 P50 = 1.7 cm / P95 = 4.7 cm、垂向 P50 = 2.0 cm / P95 = 5.0 cm、Commit 门控拦截 865 拍）。**③ Level 3 完成**（2026-12-09：首飞 `level3_20261209_210648.jsonl` 定位并修复假阻力前馈超速、涵道前飞升力损失掉高 12 cm 与远距提前 Commit 后，复飞 `level3_20261209_212201.jsonl` **连续 4/4 架次精准命中真实装甲板并全部触发计分识别**，末端垂向误差 `-6 / -2 / -1 / +1 cm`、撞击速度 `v_imp = 1.19 ~ 1.79 m/s`、过载 `8.23 ~ 16.25 g`、`0` 翻机、`0` `command_invalid`，撞后 `0.1 ~ 0.3 s` 改平、`0.7 ~ 0.9 s` 稳退锁入安全悬停，确认最低触发速度 `v_min ≈ 1.20 m/s`）。 |
> | **Phase 4.5：弱 MTF02P 降级容错 + 基地绿灯视觉归航** | **代码与仿真压测已完成 [x] / 待用户确认后部署 RV1103** | 经 RV1103 实机评估后放弃通用重型单目 VIO（实验分支已删除），保留 MTF02P 作为软辅助传感器，彻底消除对光流与 ToF 的强依赖并引入基地绿灯（`Z_green ≈ Z_armor + 10–20 cm`，`±1 m` 移动偏移，起飞直视）视觉引导：① `vision.c` 单遍 NEON 绿灯检测（YUV 绿度余量 + 自发光亮度门限 + 20 m 单单元高纯峰 + 灯对近邻加权）；② `target_eskf.c` 保留标定内参的 `ESKF_CAM_MAGIC`、预飞 `0x2F31` 加速度零偏学习、弱 ToF 下离台 `terrain_z_m` 解锁 / `0x2F31` 垂向融合 / 4 点 PnP 高度锚定 / 撞后垂向速度复位、弱光流下解耦光流与 `0x2F31` 旋翼阻力速度观测（无观测时衰减 `b_a` 防发散）、以及零 ToF 精确几何垂向门控 `dz_est = r·(green_ray_z - ray_z)` 剔除地面干扰车；③ `autopilot_core.c` 无尺度绿灯归航（PN 侧向阻尼 + 零 ToF `r_w_z` 俯仰高度 PD）、撞后锚定近距防撞底座保护、无 ToF 盲扫/后撤中性悬停与走廊限速爬升、1S 压降升力优先保护、以及无 ToF IMU 触地检测；④ `make -C onboard all test arm`（25 组原生测试 + ARMv7 交叉编译，`-Werror` 零警告）全通，`tools/eval_suite.py` 新增 `--no-flow` / `--no-tof` / `--no-green` 故障注入三工况压测。 |
> | **Phase 5：可选有界 ±15% 末端残差网络** | **待 Phase 4 后评估 [ ]** | 已在 `autopilot_core.h/.c` 预留 `residual_policy_enabled` 与 `±15%` 硬限幅接口，按路线图须等 Phase 4 真机稳定 ≥80% 后再决定是否启用。 |
>
> ---
>
> **给实现 AI 的硬约束**：
> - 严禁绕过门禁跳阶段；严禁只在 `seed=42` 上验证就宣称通过；
> - 每次改动必须通过 `make -C onboard all test arm`（同时确保 x86 原生测试与 ARMv7 RV1103 交叉编译零警告零报错）。

### Phase 0：仿真可信化 + 20 m 全场压测基准 + 离线回放（1~2 天） — **[已完成]**
- **改动文件**：`tools/webui.py`、`tools/sim_backend.py`、`sim/rmuc2027_sim.py`、`sim/rmuc2027_renderer.py`；新增 `tools/eval_suite.py`、`tools/replay_real_log.py`。
- **具体任务**：
  1. WebUI/Sim 默认真随机种子，界面展示硬件抽样摘要；新增 `cross_arena_20m_to_base_plus_x` 预设（~20 m 全程跨场）。
  2. `sim/rmuc2027_sim.py` 启用 `cmd_jitter_ms` / `telemetry_jitter_ms`、真实撞击三轴角速率（3~12 rad/s）+ AHRS `±12°` 冲击误差、Markov 70~260 ms 突发视觉丢帧、MTF02P X/Y ±15% 比例随机化、赛场低矮干扰红灯。
  3. `tools/eval_suite.py` 一键跑 **20 个随机种子 × 4 场景**（`3m 正对`、`3m 斜向 ±1.0 m/±25°`、`12.5m 绕塔`、`20m 全场跨场`，共 80 局），输出 JSON 汇总（命中率、有效命中次/分、偏下/偏侧/未抵达占比、翻机率、实际撞击速度均值与偏差）。
  4. `tools/replay_real_log.py` 可离线回灌 `work/real-flight-logs/drone-flight.jsonl` 与 `drone-hold.jsonl`。
- **验收门禁**：80 局压测脚本无人值守跑通并落盘基线 JSON；离线回放复现 `boot_id=8b590648` 全部关键帧。

### Phase 1：底层零瓶颈 + 单源标定 + 安全护栏修复（2 天） — **[软件、921600 桌面验收与 MTF02P 标定已完成]**
- **改动文件**：`firmware/betaflight/companion-2026.6.2.patch`、`onboard/msp.c`、`onboard/S99droneuart`、`onboard/fc_link.c`、`onboard/raw10.c`、`onboard/vision.c`、`onboard/vision.h`、`onboard/flight_safety.c`、`onboard/thrust_map.h`、`cfg/hardware-current.json`、`cfg/drone-sim-profile.json`、`cfg/runtime-params.json`。
- **具体任务**：
  1. UART4 升级 `921600 baud`；`fc_link.c` 全模式常驻轮询 `0x2F31`。
  2. NEON 单遍融合 RAW10→红/蓝稀疏候选区，输出 `TargetMeasurement`（4 去畸变端点 + 曝光中点时间 + 像素标准差 + 刚体长宽比门控），消除 30 ms Pass-2 卡顿。
  3. 修复 `flight_safety.c` `800×424` 边界、投影循环限幅、`75°` 撞击主动改平兼容；回退 `drone_shadow.c` 中危险的 `command_invalid → handoff.released` 永久锁死；关闭 `cfg/runtime-params.json` 中 `use_s55_approach`。
  4. **实机桌面标定（用户配合 10 分钟）**：更新真实 2.05 N 全段 `thrust_map.h` 与 MTF02P 独立 `flow_scale_x / flow_scale_y`（`flow_delay_ms = 26.5 ms`）。
- **验收门禁**：真机桌面上电实测 `camera_work_ms` P99 `< 5 ms`、`capture_age_ms` P99 `< 22 ms`、姿态遥测老化 `< 8 ms`、全模式手摇机身可读 `0x2F31` 加速度峰值。

### Phase 2：跨场抗台阶里程计 + 9 态目标相对像素空间 ESKF（2~3 天） — **[已完成]**
- **新增文件**：`onboard/target_eskf.h`、`onboard/target_eskf.c`、`onboard/tests/test_target_eskf.c`。
- **具体任务**：
  1. 实现 1.0 s 预飞陀螺零偏校准、地形台阶免疫 `z_arena / h_agl`、X/Y 校正光流 + 倾角阻力递推；
  2. 实现 9 态目标相对像素空间 ESKF（4 端点 / 2 质心重投影 + NIS/Huber 门控 + `0x2F31` 在线 $\hat{k}$ 辨识且复撞不清零 + 地面车辆高度剔除）。
- **验收门禁**：C 单元测试全部通过；20 种子 3D 仿真 + 离线回放中，基地底座 ToF 遮蔽期间相对高度误差 P95 `< 3.5 cm`、横向误差 P95 `< 3.0 cm`；20 m 跨场无视觉阶段末段漂移 P95 `< 1.8 m`（完全落入 ±12 m 视觉漏斗内）；RV1103 单步执行 `< 0.3 ms`。

### Phase 3：单一共享核心 `autopilot_core.c` 全栈合龙（2~3 天） — **[已完成]**
- **新增/重构文件**：新增 `onboard/autopilot_core.h`、`onboard/autopilot_core.c`、`onboard/tests/test_autopilot_core.c`；重构 `onboard/drone_shadow.c` 与 `onboard/full_sim_bridge.c` 为薄 HAL；更新 `tools/real_backend.py`、`tools/webui.py`、`tools/webui.html` 暴露 `strike_speed_m_s`、`cruise_speed_m_s`、`mission_profile`、`route_waypoints`。
- **具体任务**：
  1. 实现完整 8 态状态机、自适应 `d_standoff(strike_speed_m_s)`、显式 Commit/Abort 门控、解耦偏航/侧向制导、`< 0.48 m` 弹道前馈、升力绝对优先分配、75° 撞击改平与法线后撤复撞、CrashFlip 反乌龟与低电降落；
  2. 删除 `full_sim_bridge.c` 与 `drone_shadow.c` 中所有重复的旧控制逻辑，两者 100% 调同一个 `autopilot_core_step()`。
- **验收门禁（`tools/eval_suite.py` 80 局全压测，且分别验证 `strike_speed_m_s = 1.5 / 2.0 / 2.6 m/s`）**：
  - 3 m 正对 & 3 m 斜向单次装甲命中率 **≥ 85%**（对比现状 38.9% / 50.0%）；
  - 12.5 m 绕塔 & **20 m 全场跨场**成功抵达并首次命中率 **≥ 85%**，零卡死原地转圈；
  - 偏下脱靶占比 **< 5%**（对比现状 91%）；
  - 实际撞击速度与用户设定 `strike_speed_m_s` 误差 **≤ ±0.25 m/s**（电量充足时）；
  - 撞击复撞平均周期 $T_{\text{cycle}} \le 4.2\,\text{s}$，撞击翻机率 **< 5%**。

### Phase 4：真机 5 级渐进试飞与撞击速度实测标定（2~3 天，零炸机路线）
每一级均录完整 `jsonl` 并用 `tools/replay_real_log.py` 复盘合格后才解锁下一级：
1. **Level 1（室内 0.8 m 悬停，30 s） — [已完成，2026-12-09]**：已通过真机复飞验证（`work/real-flight-logs/phase4/level1_20261209_194048.jsonl`）：29.4 s 连续悬停、光流 100.0%、零 `command_invalid`、稳态 20 s 高度误差 P95 = 3.5 cm（`< 4 cm`）、水平 P50 = 8.1 cm / P95 = 15.1 cm、`k_hat = 0.933`、`gy_rms = 0.27 rad/s`；并同步落地 MicroSD 32 MiB 非覆盖日志、双 LED 状态灯（GPIO118/34）与 ~15 s 电池快启。
2. **Level 2（3 m 视觉 Standoff 对准，屏蔽 Commit） — [已完成，2026-12-09]**：首飞即达标（`work/real-flight-logs/phase4/level2_20261209_204543.jsonl`）：50.4 s 连续飞行、0.23 s 锁靶、自主前飞 3.25 m 精准刹停于 `d_standoff = 85 cm`；28 s 核心稳态窗内横向对准 P50 = 1.5 cm / P95 = 4.6 cm、垂向齐平 P50 = 2.0 cm / P95 = 5.0 cm、100% 锁靶、Commit 门控转绿 865 拍并安全拦截、零冲撞零 `command_invalid`。
3. **Level 3（单次受控撞击 + 装甲触发速度实测标定！） — [已完成，2026-12-09]**：修复涵道前飞升力损失掉高与假阻力超速后，`work/real-flight-logs/phase4/level3_20261209_212201.jsonl` 连续 4/4 架次精准命中装甲板并全部触发识别（末端垂向误差 `-6 / -2 / -1 / +1 cm`、`v_imp = 1.19–1.79 m/s`、`imp_g = 8.23–16.25 g`、`0` 翻机、`0` `command_invalid`，撞后 `0.1–0.3 s` 改平、`0.7–0.9 s` 稳退悬停），确认 $v_{\min} \approx 1.20\,\text{m/s}$；已在 WebUI 真机操作台与程序参数页双处暴露 `strike_speed_m_s`（`1.00–3.20 m/s`）供随时调节。
4. **Level 4（3 m 连续活塞复撞，3~5 连击） — [已升级撞后逃逸矢量融合恢复 + 双风格复撞，待真机复飞验证]**：针对实飞 batch2/batch3 撞后大倾角甩飞与缓慢恢复，以及 3D 仿真 `+14°` 上仰相机退回失明、基地斜裙 ToF 假爬升、撞后光流角速率抖动跳变与基地上方近地保护误锁问题，重构了共享核心：
   - **逃逸矢量融合改平（`AP_IMPACT_ARREST` + `flight_safety.c`）**：引入 SO(3) 简化姿态 + 陀螺进动超前补偿、偏航速率置零保 1S 混控余量、推力方向指向基地/侧向/大倾角时降推力防甩飞，以及与偏航解耦的快速出口（约 `0.15–0.17 s` 直接衔接退回）；
   - **估计器抗撞击/斜裙加固（`target_eskf.c`）**：撞击瞬间重置前冲假速度并保留 `k_hat/b_a/ego_pos`，新增撞后 150 ms + 角速率剧变 `w_span` 光流消隐与旋转物理方差膨胀，及基地斜裙自由飞行陡阶 + 运动学斜坡门控地形吸收；
   - **两阶段退回与双拐点风格（`restrike_style`: `conservative` / `pendulum`，弱 MTF02P 自动回退保守）**：Phase A 快速脱离盲区（解除基地裙边/顶棚上方的 `near_floor_guard` 误锁，后退硬墙约束在 `1–2 m` 内），Phase B 前倾刹车让 `+14°` 相机正对装甲板提前锁定 4 点 PnP；未见 heldout 种子（`seed 200..207` 4 场景 32 局）较基线单次装甲命中率由 `52.2%` 提升至保守 `91.3%` / 钟摆 `93.3%`、`0%` 翻机、钟摆中位周期 `3.97 s`（`1.45 m/s` 实机速度挡位 8 局 24/25 = `96.0%`、均值周期 `3.56 s`、`12.42 hits/min`），`--no-flow`/`--no-tof` 故障注入均 `0` 翻机并自动回退保守模式。
5. **Level 5（10 m → 20 m 真场地全程自主跨场打击）**：先测 10 m 直线走廊+漏斗捕抓，再上真实 20 m 起飞坪全路线，微调 `route_waypoints` 坐标后连续验证 ≥5 局全流程自主起飞→跨场→连击。

### Phase 5（可选进阶）：有界末端残差网络
- **启动门槛**：仅当 Phase 4 真机全流程已稳定达到 ≥80% 命中率，且赛场竞争需要进一步压榨极限复撞速率时启动。
- **设计红线**：输入只允许干净 ESKF 相对状态（严禁 `z=30 m` 历史毒化）；输出严格限幅在物理基线指令的 **`±15%`** 以内；在修复后的真实 2.05 N + 完整域随机化环境中与 `flight_safety` 闭环训练，并在 50 局独立未见随机种子压测中吞吐提升 ≥15% 且最差种子零退化才允许部署真机。
