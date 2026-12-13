# 真机试飞 Bug 日记（Flight Bug Journal）

> **致后续维护者与 AI 助手**：
> 1. 排查任何真机试飞异常前，**先通读本文件**，确认是否属于历史根因复发，避免破坏已有的设计红线。
> 2. 每次分析真机飞行日志、定位并修复新 Bug 后，**必须按文末模板在本文件追加新条目**（写清日志来源、现象、根因链、修复代码、回归测试与设计红线）。
> 3. 本文件仅记录**真实试飞暴露出的根因 Bug**，保持精炼、数据可追溯，不堆砌流水账。

---

## Bug #001 · 撞击恢复失败 & 目标正对前悬停死锁不突击

- **日期**：2026-12-13（早期统一架构首飞）
- **日志 / 提交**：`96cff9e` 之前两轮真机试飞
- **试飞现象**：
  1. 第一次试飞：飞机先在目标侧边停留，人工转正目标后成功突击撞击，但撞击后恢复失败。
  2. 第二次试飞：飞机一直在目标前方悬停定住，即便人工将装甲板正对飞机，也不前进撞击。
- **根本原因**：
  1. **AHRS 零偏学习被错误拉回**：Betaflight 存在约 `2°~3°` 静态 AHRS 零偏，但 `0x2F31` 加速度融合在悬停时错误将水平偏置 `b_a` 拉向 `0`，导致飞机持续存在未补偿的横向偏航/侧漂。
  2. **`armor_yaw_rad` 僵死死锁**：靶板法向初值偏差约 `20°` 时，近距离冷静悬停下法向估计未松弛，导致计算出的横向偏差 `lat_left` 长期大于 `AP_STANDOFF_ALIGN` 的突击门控阈值，永远无法进入 `AP_COMMIT_STRIKE`。
- **修复与关键位置**：
  - [target_eskf.c](../onboard/target_eskf.c)：修正 `0x2F31` 与 `b_a` 的耦合，确保 AHRS 零偏完整收敛；在近距离居中悬停时温和松弛陈旧 `armor_yaw_rad`。
  - [autopilot_core.c](../onboard/autopilot_core.c)：完善 `AP_IMPACT_ARREST` 改平与推力方向安全门控。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_ahrs_bias_learning_and_close_yaw_relaxation`
- **设计红线**：绝不要用 `0x2F31` 水平加速度把已收敛的 AHRS 零偏 `b_a` 强行拉回 0。

---

## Bug #002 · 12 连击后越撞越偏（绕靶漂移 + 滚动快门深度跳变）

- **日期**：2026-12-13
- **日志 / 提交**：`96cff9e`（`Stabilize multi-hit ESKF alignment, orthogonal 4-pt update, and recovery control`）
- **试飞现象**：真机实现 12 连击，但随着撞击次数增加，每次退回对准逐渐偏离装甲板中心，越往后越偏。
- **根本原因**：
  1. **无磁力计航向累积漂移**：每次 9–14 g 撞击会导致 Betaflight 无磁力计 AHRS 航向漂移 `2°~6°`，而旧 9 态 ESKF 假设靶板法向固定不变，退回与进攻轴逐渐相对真实装甲板旋转（绕靶漂移）。
  2. **序贯 4 端点 PnP 对横滚延迟敏感**：按 L-top → L-bot → R-top → R-bot 顺序逐点更新时，滚动快门与横滚延迟会放大单灯条奇异性，导致单帧 `±1.2 m` 深度跳变并误拒收右灯条。
- **修复与关键位置**：
  - [target_eskf.h](../onboard/target_eskf.h) / [target_eskf.c](../onboard/target_eskf.c)：升级为 **10 态 ESKF**，将 `armor_yaw_rad`（`x[9]`）纳入状态并在每次撞击时膨胀 `P[9][9]` 以便重捕后立刻重锁真实法向；改用**中心方位 + 精确逆跨度线性化横纵基线 `(u_c, v_c, d_u, d_v)` 正交 4 端点更新**。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_10state_armor_yaw_multi_hit_drift_and_bloom_immunity`、`test_orthogonal_4pt_roll_tilt_and_altitude_anchor`
- **设计红线**：禁止退回逐端点序贯更新；每次撞击必须膨胀 `P[9][9]` 并允许退回重捕后重新估计靶板法向。

---

## Bug #003 · 撞击后恢复向目标右上角“抽动” + 丢目标后越飞越高

- **日期**：2026-12-13
- **日志 / 提交**：`96cff9e`
- **试飞现象**：撞击 4–5 次后每次恢复都向目标右上角猛抽一下；丢目标后飞机找不到靶，同时高度缓慢持续往上飘。
- **根本原因**：
  1. **盲退阶段猛追未确认横向里程计**：`AP_RETREAT_RESET` 在 `!retreat_seen_fresh`（未重见目标）期间仍按高增益横向纠偏（可达 `±1.1 m/s`），叠加高速后退时 `c1_h=0.80` 虚高阻力把 `b_a` 泵偏，导致每次撞击后向右上方猛甩。
  2. **失锁后相对靶高 `x[2]` 脱耦**：长时间看不到目标时，`x[2]` 仅靠开环积分与真实高度 `z_arena_m` 脱耦，且 `AP_STANDOFF_ALIGN` 未将目标高度锚定到已知靶高（`aim_altitude_m ≈ 1.05 m`）或超时切回搜索，导致高度越飘越高。
- **修复与关键位置**：
  - [autopilot_core.c](../onboard/autopilot_core.c)：盲退阶段改用温和横向阻尼与保升力倾角限幅；`AP_STANDOFF_ALIGN` 失锁 `>350 ms` 锁定 `aim_altitude_m`、`>2.2 s` 自动回退 `AP_LONG_RANGE_FUNNEL` 扫描重搜。
  - [target_eskf.c](../onboard/target_eskf.c)：水平阻力修正为真机实测区间 `0.15..0.25 s^-1` 并在大机动时降低 `q_ba`；无视觉且 ToF 健康时将 `x[2]` 软锚定至 `aim_altitude_m - z_arena_m`。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_orthogonal_4pt_roll_tilt_and_altitude_anchor`（Part 3）
- **设计红线**：高速退防/机动时不得把虚假高阻力泵进 `b_a`；盲视期间 `x[2]` 必须与 `aim_altitude_m` 保持一致性锚定。

---

## Bug #004 · 突击末段撞击位置持续偏高甚至越顶脱靶

- **日期**：2026-12-13
- **日志 / 提交**：`e7ffcb6`（`fix(autopilot): eliminate terminal vertical ballooning and over-the-top miss`）
- **试飞现象**：长时试飞整体稳定，但多数撞击落在装甲板偏上位置，其中出现一次从目标上方飞越脱靶。
- **根本原因**：
  1. **70 ms 俯仰-速度滞后导致末段超速**：`AP_COMMIT_STRIKE` 设定 `1.45 m/s` 时因光流与俯仰响应滞后实际冲到 `2.0+ m/s`。
  2. **末段猛抬头刹车 + 虚假升力前馈引发垂直上浮**：进入 `AP_TERMINAL_BALLISTIC` 后速度超标触发大幅负加速度（机头上仰至 `-14°`），叠加代码中残留的 `+0.20 * v_h^2` 向上前馈与真机前飞平移升力，在最后 `0.48 m` 内产生明显“抬头爬升”气动气球效应。
- **修复与关键位置**：
  - [autopilot_core.c](../onboard/autopilot_core.c)：突击与弹道阶段加入 `70 ms` 俯仰速度超前预测；移除 `+0.20 * v_h^2` 虚假向上前馈；垂直目标改为正中心 `rel_z -> 0`；末段弹道刹车加速度限幅 `af_min = -0.85 m/s^2`（限制最大抬头角约 `-5°`）。
- **回归测试**：`onboard/tests/test_autopilot_core.c` + 3D 闭环 `eval_suite`（`high_count=0`，`abs_dz_p95=3.7 cm`）
- **设计红线**：末段弹道阶段禁止大幅抬头急刹（`af_min` 不得过深）及无实测依据的 `+v_h^2` 向上前馈。

---

## Bug #005 · 撞击后救机下坠触发 `terrain_z_m` 单向正反馈棘轮，坠地后贴地乱飞

- **日期**：2026-12-13
- **日志 / 提交**：`work/real-flight-logs/drone-flight.jsonl`（`boot_id=7c9fbc5e-2eb6-471f-b00c-1ca6fc10e337`, `pid=809`, `t=64.42s ~ 72.86s`）
- **试飞现象**：约 22 m 长距离绿灯接近和前 4 次撞击完全正常；第 4 次撞击恢复期间飞机高度突然掉到极低（2~5 cm 贴地），之后长达 7 秒无法爬升并贴地乱飞，直至手动上锁。
- **根本原因**：
  1. **地形上升分支对称滥用极松斜坡阈值，形成无界正反馈棘轮**：[target_eskf.c](../onboard/target_eskf.c) 原本为了吸收“退防离开 RMUC 基地底座时缓慢下降斜坡”，在 `target_anchored=1` 时将阈值降到 `4 mm / 8 mm` 并加入 `steep_freeflight_step`，但错误地**对称套用到了地面升高分支（`raw_jump < 0, slope_err < 0`）**。
  2. Hit 4 撞击剧烈翻滚（`roll=+21.7°, pitch=+34.8°, imp_g=10.89g`），在 `t=64.835s`（撞击后 `414 ms > 220 ms`）动力学预测因大油门超前认为 `vz` 已回正（`+0.03 -> +0.25 m/s`），而真机仍在以 `-0.8 ~ -1.5 m/s` 下坠（ToF 每 20 ms 降 `15 ~ 27 mm`）。结果连续 **~47 帧（0.97 s）** 全部命中地面升高吸收分支，跳过了 ToF 对 `z_arena_m`/`vz_m_s` 的修正，将 `terrain_z_m` 单向棘轮推高至 **`+1.07 m`**；高度环误以为自己在 `1.08 ~ 1.12 m` 持续减油门（`T=0.88~0.95`），亲手将真机按到地板（`tof=20 mm`）。
     - （同场飞行 Hit 1、Hit 3 后 `terrain_z_m` 也已误抬至 `+0.288 m / +0.254 m`，仅因退远时离地 `> 0.45 m` 侥幸衰减恢复。）
  3. **贴地衰减死锁 + 光流关断导致乱飞**：坠地后所有 `terrain_z_m` 衰减出口均要求 `raw_h > 0.25~0.45 m`（且未锁定时要求 `terrain_z_m < 0.55 m`），导致 `raw_h=0.02~0.05 m, terrain_z_m=1.07 m` 永久死锁；同时 `h_agl_m < 0.07 m` 强制关断光流（`flow_ok=0`），`AP_LONG_RANGE_FUNNEL` 丢目标偏航扫描叠加擦地撞击，表现为贴地乱飞。
- **修复与关键位置**：
  - [target_eskf.h](../onboard/target_eskf.h) / [target_eskf.c](../onboard/target_eskf.c)：
    1. 严格区分**地面下降**（下界 `0 m` 天然收敛，保留基地斜坡精细跟踪）与**地面升高**（严控阈值 `raw_jump < -0.032 m && slope_err < -0.035 m`、要求 `cos_tilt >= 0.90`、非下坠 `vz > -0.25 m/s`、撞击后 `1.2 s` 内禁止斜坡上升吸收）；
    2. 对地面升高增加硬物理安全边界：离地 `raw_h < 0.28 m` 严禁吸收升高、离起飞高台后 `terrain_z_m` 上限 `0.72 m`、连续吸收熔断（`<= 14` 帧且累计 `<= 0.65 m`）；
    3. 增加**低 AGL 脱锁快速恢复**：离起飞高台后若 `airborne && raw_h < 0.24 m && terrain_z_m > 0`，每 ToF 帧快速衰减 `terrain_z_m *= 0.70`；解除未锁定平地衰减的 `0.55 m` 人为上限。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_post_impact_descent_no_terrain_ratchet_and_low_agl_recovery`（覆盖 Hit 4 复现、贴地死锁解除与 Pad 2 高台起飞保护）
- **设计红线**：
  - 绝不允许无界对称吸收负 ToF 跳变作为“地面升高”；
  - 当真实 `raw_h < 0.28 m` 逼近地板时，安全优先——宁可立刻拉起，绝不假设地面长高；
  - 任何 `terrain_z_m` 衰减路径不得因 `raw_h` 过低或 `terrain_z_m` 过大而形成不可恢复的死锁。

---

## Bug #006 · 远距离绿灯归航跨源“乒乓跳变”抖动 + 巡航限速过慢

- **日期**：2026-12-13
- **日志 / 提交**：`work/real-flight-logs/drone-flight.jsonl`（`pid=812`, `t=46.16s ~ 59.49s`）
- **试飞现象**：从约 21 m 外飞向目标时均速偏慢（`1.80 m/s`，全程耗 `13.3 s`），且机身在远距离接近阶段肉眼可见地持续左右抽动。
- **根本原因**：
  1. **多绿光目标无状态乒乓跳变直接冲击横滚/偏航**：场景地平线附近存在 2~3 个分数接近的绿光源，`extract_green_beacon` 每帧无状态取最大分，导致 `10.3 s` 巡航内 `green_cx` 发生 **97 次 `> 40 px` 跳变**（典型 `100~140 px`，`t=54.5s` 单帧跳变 `586 px`）。[target_eskf.c](../onboard/target_eskf.c) 无门限直接差分 `raw_dyaw = Δyaw / 0.014s` 打满 `±2.5 rad/s`，经 PN 横向阻尼与偏航跟踪把 `rc_roll` / `rc_yaw` 瞬间砸偏 `±100~150 µs`；叠加上远距离全程 `±7°~20°` 的正弦 `yaw_weave`，进一步放大摇头并把边缘干扰灯晃进视野。
  2. **三层叠加限速**：`AP_LONG_RANGE_FUNNEL` 绿灯归航硬限速 `2.05 m/s` 且 `green_area_px > 260` 即提前减速；`AP_LONG_RANGE_FUNNEL` 被归入 `hover_regime` 关闭了水平阻力前馈（`c1_h_ff = 0`），导致稳态掉速约 `0.25 m/s`；`3.8 m` 进入 `AP_STANDOFF_ALIGN` 后速度上限又骤降至 `1.15 m/s`。
- **修复与关键位置**：
  - [target_eskf.h](../onboard/target_eskf.h) / [target_eskf.c](../onboard/target_eskf.c)：为世界系绿灯射线加入**空间连续性门控**（锁定后拒绝单帧 `> 8°` 跳变，需新源连续稳定 `>= 6` 帧才无冲击切源），并以 `45 ms` 低通平滑射线后再差分 `green_yaw_rate_rad_s`、`120 ms` 平滑 `green_area_px`。
  - [autopilot_core.c](../onboard/autopilot_core.c)：远距离 `AP_LONG_RANGE_FUNNEL` 在电池健康（`>= 2.95 V`）时开启真实阻力前馈 `c1_h_ff = 0.20`、放开上限至配置 `cruise_speed_m_s`（上限 `2.55 m/s`，低压 `< 3.00 V` 自动平滑退让避免 1S 跌破推力拐点）、移除远距离持续 `yaw_weave`（仅在近距 `area > 300 px` 仍未见灯条时温和摆扫），并提前强化 `AP_STANDOFF_ALIGN` 高速入场刹车防止冲入盲区。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_green_continuity_and_tof_step_off_vz_safety`、`onboard/tests/test_autopilot_core.c` → `test_impact_arrest_falling_lift_and_fast_green_cruise`
- **设计红线**：绝不要把未经过世界系角度门控与平滑的原始单帧绿灯质心直接差分灌入 PN 横向加速度与偏航指令。

---

## Bug #007 · 撞击后越过靶座 ToF 阶跃回跳泵出虚假高速爬升 `vz`，引发二次砍油门坠地锁桨

- **日期**：2026-12-13
- **日志 / 提交**：`work/real-flight-logs/drone-flight.jsonl`（Hit 9 `t=92.94s ~ 94.30s`；Hit 10 `t=114.15s ~ 115.26s` 完全复现）
- **试飞现象**：前 8 次连击均正常恢复（验证 Bug #005 已治愈），但第 9 次撞击（以及捡起后第 10 次撞击）在大倾角反弹下坠并掠过靶座边缘后，离地 30~60 cm 处突然失去升力砸地翻车，触发 `AP_GROUND_TURTLE` 锁桨。
- **根本原因**：
  1. **大倾角下坠阶段 `AP_IMPACT_ARREST` 升力保底不足**：Hit 9 后仰 `-41.7°`（远离靶面）时 `f_danger_cap` 将总推力压低至 `0.75 N`（Hit 10 倾角 `56°` 时压至 `0.64 N`），竖直分力远小于重力，将下坠速度加速到 `-1.54 ~ -2.98 m/s`。
  2. **ToF 离开靶座回跳制造虚假正 `vz` 尖峰**：下坠掠过目标底座/支架时 `tof` 骤降至 `294 mm`（Hit 9，`raw_h=0.276 m < 0.28 m` 未触发 `hard_cliff_up`）或 `124 mm`（Hit 10），连续融合把 `z_arena_m` 拉低至 `0.21 m` / `0.02 m`。退离支架回到地面上方时 `tof` 跳回 `569 mm` / `761 mm` 触发 `hard_cliff_down`，但此时 `terrain_z_m` 已为 `0` 无法扣减，留下 `+0.35 ~ +0.74 m` 正向静态位置差 `z_err`。随后真机虽正以 `-1.4 ~ -2.0 m/s` 急速下坠（`tof` 逐帧单调减小），α-β 滤波器仍将正 `z_err` 乘以 `7.7 s⁻¹` 注入 `vz_m_s`，把 `vz` 反向泵成 **`+0.93 m/s`（Hit 9）/ `+1.83 m/s`（Hit 10）**，导致控制器误判“高速爬升”而把推力砍至 `1.06 N` / `0.57 N`，亲手把飞机放砸地面。
- **修复与关键位置**：
  - [target_eskf.c](../onboard/target_eskf.c)：① `hard_cliff_down` 中若 `terrain_z_m` 扣减到 `0` 后仍有 `> 5 cm` 未吸收正向台阶差，直接对齐 `z_arena_m = raw_h` 而不向 `vz_m_s` 注入正向速度尖峰；② 连续融合增加**速度符号一致性保护**，当 `z_err > 0.08 m` 但实测 `raw_jump / tof_dt < -0.15 m/s`（正在下坠）时，禁止给 `vz_m_s` 加正值，改为加快位置追赶并向实测 ToF 下降率融合。
  - [autopilot_core.c](../onboard/autopilot_core.c)：`AP_IMPACT_ARREST` 中当 `v_z < -0.45 m/s` 且未倒扣/未直冲靶面（`cos_tilt >= 0.50 && into_base < 0.45`）时，按下降速度平滑抬高 `f_danger_cap` 至 `0.98..1.32 * mg / k_hat`（低空 `< 0.50 m` 保底 `1.25 * mg / k_hat`）。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_green_continuity_and_tof_step_off_vz_safety`、`onboard/tests/test_autopilot_core.c` → `test_impact_arrest_falling_lift_and_fast_green_cruise`
- **设计红线**：
  - 绝不允许正高度阶跃残差 `z_err > 0` 在原始 ToF 正在单调下降（`d(raw_h)/dt < 0`）时把 `vz_m_s` 反向泵正；
  - `AP_IMPACT_ARREST` 在背向靶面且显著下坠时不得将推力压至远低于悬停重力。

---

## 新增记录模板

```markdown
## Bug #NNN · <一句话概括现象与根因>

- **日期**：YYYY-MM-DD
- **日志 / 提交**：`work/real-flight-logs/...` / `<commit>`
- **试飞现象**：<真机表现与发生阶段>
- **根本原因**：<完整数据流/控制流/物理因果链，给出关键时间戳与数值>
- **修复与关键位置**：<修改的文件与核心算法调整>
- **回归测试**：<新增的单元测试 / 仿真验证结果>
- **设计红线**：<后续迭代严禁破坏的约束>
```
