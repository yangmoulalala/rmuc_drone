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

## Bug #008 · V2 首飞无光流/贴地 `0x2F31` 加速度阻力泵出 `±3.9 m/s` 幻觉速度 + 大偏航搜索饱和憋出 `M3` 脱步翻滚

- **日期**：2026-12-15（V2 2S 105 g + `LYIF722DUAL` 2 Mbps `0x2F32` 首飞）
- **日志 / 提交**：`work/v2-logs/v2_flight_1.jsonl`（Episodes #4/#5/#7/#8/#11）+ 飞控 1 kHz 黑盒 `work/v2-logs/bb_eps4_8.bbl`、`bb_ep11.bbl`
- **试飞现象**：
  1. 手动模式飞行正常，但多次自主试飞失控：Episode #5 (`t=155.65s`) 与 #7 (`t=191.21s`) 大倾角向左狂飙撞墙；Episode #11 (`t=306.81s`) 地面起飞油门拉到 `1635` 却压在地板上左右打滚无法离地。
  2. Episode #8 (`t=235.01s`，黑盒 `t=254.688..255.709s`) 在光流正常（`fq=112`）下空中切 `OVERRIDE` 后不足 1 秒突然向左后方翻滚坠地。
- **根本原因**：
  1. **无光流/贴地 `3B` 加速度阻力项泵出 `±3.5..3.96 m/s` 幻觉速度**：[target_eskf.c](../onboard/target_eskf.c) `3B` 分支在 `!flow_valid` 时未门控 `acc_calib_done` 与离地高度 `h_agl_m`，且观测方差过硬（`r_v = 0.85^2`）。空中接管（`airborne_start` 未做地面静止 `acc_bias_g` 校准）遇暗地面光流 `fq=0` 时，未校准水平加速度被除 `c_drag_obs=0.78` 在 `0.1–0.3 s` 内泵出 `vf=+3.86 / vl=-3.42 m/s`，控制器维持 `-17.6°..-26.8°` 横滚撞墙；地面起飞第 1 帧（`tof=20 mm, h<0.07 m` 光流关闭）地板倾斜/起转振动在 `14 ms` 内把 `vl` 泵至 `-1.71 -> -3.96 m/s`，控制器在地板上猛打反向横滚导致无法离地。
  2. **偏航搜靶指令过猛（`-92 deg/s`）叠加重心偏左触发 `M3` ESC 脱步**：黑盒证实 `Sess #6` (`t=254.688s`) 空中接管无缓冲直接进入 `AP_LONG_RANGE_FUNNEL` 并将偏航设定点推至 `-76..-92 deg/s`；在机身偏航受阻/尚未完全放稳的 `433 ms` 内 Betaflight 偏航 `I[2]` 顶死 `-320`，叠加 V2 机身重心明显偏左（悬停左电机 `1250–1550` vs 右电机 `850–950`），将左后 `M3` 持续顶在 `2047` 憋出 ESC 脱步（`t=255.121->255.156s` 电池电压从 `7.61 V` 瞬间弹回空载 `8.08 V`、`accZ` 掉至 `+0.21 g`，随后以 `gy=[-535,-339,+356] deg/s` 向左后方自由落体翻滚）。
  3. 同步发现 [autopilot_core.c](../onboard/autopilot_core.c) 中 5 处巡航降速电压判断仍硬编码 1S 阈值（`2.82/2.92/2.95/3.00 V`），在 2S 电池下永不触发。
- **修复与关键位置**：
  - [target_eskf.c](../onboard/target_eskf.c)：`3B` 阻力速度更新增加硬门控（必须 `acc_calib_done == 1` 且离地 `h_agl_m >= 0.18 m` 且低振低倾角 `cos_tilt > 0.85, impact < 1.45 g`），方差柔化至 `2.2^2`、限幅 `±2.2 m/s`；未满足条件时改为温和零速阻尼，严禁制造幻觉速度。
  - [autopilot_core.c](../onboard/autopilot_core.c)：① `AP_TAKEOFF_CLIMB` 离地前（`tof_valid && h_agl_m < 0.12 m`）强制水平起飞（`ax=ay=0`、限倾角 `0.10 rad`）；② `airborne_start` 切入 `AP_LONG_RANGE_FUNNEL` 增加 `0.6 s` 稳态航向保持缓冲；③ 将无目标搜靶偏航速率上限降至 `0.95 rad/s`（`54 deg/s`，连续巡扫 `45 deg/s`）、绿灯跟踪上限降至 `1.15 rad/s`；④ 全部巡航电压判断改为按 `battery_filtered_v / HARDWARE_BATTERY_CELLS` 单芯比较。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_noflow_uncalibrated_accel_and_ground_takeoff_safety`、`onboard/tests/test_autopilot_core.c` → `test_airborne_start_yaw_calm_and_ground_takeoff_level`
- **设计红线**：
  - 绝不允许在未完成地面静止 `acc_bias_g` 校准或未离地（`h_agl_m < 0.18 m`）时用 `0x2F31` 水平加速度反推速度；
  - 地面起飞离地前必须保持水平姿态目标，禁止在地板上追踪横向速度误差；
  - 空中接管与盲搜偏航速率必须留足小桨电调混控余量，禁止瞬间高偏航指令把单侧电机顶死饱和脱步。

---

## Bug #009 · 无光流绿灯前飞通过 `P[6..7][3..4]` 把前飞推力泵成虚假 `b_a` + 绿灯多源劫持偏右撞障碍 & `target_color` 切红未重启生效

- **日期**：2026-12-15（V2 修复 Bug #008 后的连续真机试飞）
- **日志 / 提交**：`work/v2-logs/v2_flight_2a.jsonl`（Ep #1/#3 绿灯引导偏右撞障碍）、`work/v2-logs/v2_flight_2b.jsonl`（Ep #1/#2/#3 面对目标全程 `vis=0` 原地转圈搜靶）
- **试飞现象**：
  1. 前两次绿灯引导试飞（`v2_flight_2a.jsonl`，暗地面 `fq=0, flow_ok=0`）：起飞后前飞过程中机身逐渐右偏（Ep #1 航向 `356.7° -> +18.5°`，Ep #3 `341.3° -> +19.3°`），并保持 `+20.6°` 满俯仰高速冲向右侧障碍物撞击。
  2. 后三次面对目标试飞（`v2_flight_2b.jsonl`，光流正常 `fq=95..138`）：飞机稳定悬停 15–23 秒不失控，但将装甲板放在正前方时全程 `vis=0`，始终原地旋转搜靶不前进。
- **根本原因**：
  1. **无光流速度阻尼经协方差耦合 `P[6..7][3..4]` 污染 `b_a` 并顶死 `+20.6°` 俯仰**：[target_eskf.c](../onboard/target_eskf.c) 在 `!flow_valid && !tight_armor` 时虽衰减 `x[6..7]`，但仍调用全 10 态 `eskf_scalar_update(H[3..4]=1)` 融合粗阻力/零速阻尼；70 Hz 下正向俯仰推力与低估速度（`vf` 被压死在 `0.65 m/s`）的残差经 `K[6..7]=P[6..7][3..4]/S` 被持续泵进 **`b_a = (-0.68, +0.41) m/s²`**，导致俯仰顶死 `+20.6°` 上限（把绿灯顶到画面最边缘 `gy=300/320`）并叠加持续横向偏置。
  2. **多源绿光竞争下 6 帧（`85 ms`）切源门槛过低**：`v2_flight_2a.jsonl` 视野内同高度（仰角 `+9°..+11°`）存在多个间距约 `9°` 的绿色光源/反光点（绝对航向 `-12° / -4° / +7° / +17°`）；起飞对准 `-4°` 后，右侧 `+17°` 光斑连续胜出 6 帧即劫持绿灯锁，将航向拉偏 `+21°..+38°` 直飞右侧。
  3. **`target_color` 配置未生效导致红蓝不匹配**：`v2_flight_2b.jsonl` 运行进程 `pid=1273` 启动于开机 `00:00:15`，命令行固定为 **`--target-color blue --low-battery 6.80`**；`00:02` 虽将 `/oem/drone/runtime_params` 改为 `target_color=red`，但：① 未重启策略服务且 [policy_supervisor.sh](../onboard/policy_supervisor.sh) 仅在 `while` 循环外 `source` 一次 `camera_config.sh`，重启子进程也不会重读新参数；② [real_backend.py](../tools/real_backend.py) 的 `low_battery` 校验上限仍写死 1S `(2.4, 4.2)`，顺带把 `6.80 V` 静默截断为 `2.80 V`。
- **修复与关键位置**：
  - [target_eskf.c](../onboard/target_eskf.c)：① 新增解耦速度更新 `eskf_vel_only_update()`，在 `!flow_valid && !tight_armor` 时仅更新 `x[3..4]` 并清零 `P[3..4][6..7]`，彻底杜绝无光流阶段向 `b_a` 泵入虚假加速度偏置；② 绿灯在已锁定且新鲜时切源门槛由 `6` 帧（`85 ms`）提高至 `18` 帧（`250 ms`），抵御间歇性竞争绿光/反光劫持。
  - [autopilot_core.c](../onboard/autopilot_core.c)：① 绿灯归航在 `!flow_valid` 时限幅 `max_tilt=0.22 rad (12.6°)` 与 `v_cap=1.40 m/s`，避免盲飞顶死 `+20.6°` 俯仰丢视野；② 按用户要求恢复 `AP_LONG_RANGE_FUNNEL` 搜靶偏航速率至原版（`±32°*sin(2.1t)`、`72°/s` 连续扫、`1.6 rad/s` 盲搜上限、`1.8 rad/s` 绿灯上限），保留 `0.5 s` 空中接管稳态缓冲。
  - [policy_supervisor.sh](../onboard/policy_supervisor.sh)：将 `. "$BASE/camera_config.sh"` 移入 `while :;` 循环内，每次启动/重启自动重载最新 `runtime_params` / `mtf_calib` / `camera_mode`。
  - [real_backend.py](../tools/real_backend.py)：放宽 `low_battery` 参数边界至 `(2.4, 8.8)` 兼容 1S/2S。
- **回归测试**：`onboard/tests/test_target_eskf.c` → `test_noflow_uncalibrated_accel_and_ground_takeoff_safety`（Part 3 复现无光流 `+18°` 前飞 `|b_a| < 0.02`）与 `test_green_continuity_and_tof_step_off_vz_safety`（8 帧竞争源不劫持、18 帧平滑切源）；`onboard/tests/test_autopilot_core.c` → `test_airborne_start_yaw_calm_and_ground_takeoff_level`。
- **设计红线**：
  - 无光流兜底阻尼严禁通过 `P[6..7][3..4]` 协方差耦合修改不可观的 `b_a`；
  - `policy_supervisor.sh` 必须在拉起 `drone_shadow` 循环体内加载 `camera_config.sh`，确保参数改动重启即生效；
  - 任何后端配置校验不得把 2S 电压参数静默截断到 1S 区间。

---

## Bug #010 · V2 2S 高频电机振动穿透 `0x2F31` 峰值保持，在距靶 64 cm 处提前误判撞击并触发二次假撞

- **日期**：2026-12-15（V2 首次完整视觉锁靶与突击试飞）
- **日志 / 提交**：`work/v2-logs/v2_flight_3.jsonl`（`pid=1276`, `t=48.279..58.078s` 连续 3 次突击全部复现）
- **试飞现象**：V2 正常起飞、巡航并从 `6.7 m` 稳定锁定红色装甲板，进入 `AP_STANDOFF_ALIGN` 对准后正常启动 `AP_COMMIT_STRIKE` 前冲，但**每次飞到距装甲板约 `0.64 m` 时突然提前刹车回退并在原地转向**（视觉上像误以为已脱靶/撞完），3 次尝试均未接触到装甲板；而 V1 机型无此问题。
- **根本原因**：
  1. **V2 2S/ICM42688P 自由飞行振动底噪远高于 V1 1S/BMI270**：飞控 `imuDroneSamplePreFilterAccel()` 在 25 Hz PT2 滤波前直接对 1 kHz 原始加速度做单极 `alpha=0.35`（~85 Hz）滤波与 `120 ms` 峰值保持。实测静态怠速下 `imp_g=0.01..0.39 g, fwd_g=0.01..0.19 g`（零偏正常），但一旦起飞悬停，V2 2S 高转速电机/机架振动在 6,343 帧无撞击自由飞行日志（`v2_flight_2a/2b/3.jsonl`）中产生持续 **`fwd_g` 中位 `1.07..1.68 g`（P99 `2.40 g`、峰值 `2.55..3.34 g`）** 与 **`imp_g` 中位 `2.29..2.43 g`（峰值 `3.98..4.08 g`）**；而 V1 自由飞行 `fwd_g` 仅 `0.09..0.24 g`。
  2. **静态撞击阈值与硬编码双因子门槛被 V2 悬停底噪常时击穿**：[autopilot_core.c](../onboard/autopilot_core.c) `detect_impact_trigger()` 沿用 V1 阈值 `impact_fwd_decel_g = 1.00 g` 及硬编码 `tot_g >= 2.40 && fwd_dec >= 0.65`，导致 V2 空中几乎每帧均返回 `1`。每次进入 `AP_COMMIT_STRIKE` 一旦满足提前撞击门控 `elapsed_ms >= 140 && r_fwd < 0.65 m`（`t=48.421 / 52.764 / 57.721 s`, `zv=0.64..0.66 m`, `fwd_g=1.36..2.30 g`），立刻误触发 `commit_impact`（`hits=1/2/3`），`target_eskf_on_impact()` 将估计距离从 `0.64 m` 瞬移归零到 `+0.14 m`；机身惯性前冲至 `0.50 m` 时估计距离变为负值（`-0.22..-0.54 m`），触发原地掉头；同时进入 `AP_RETREAT_RESET` 后 `171 ms`（`elapsed_ms >= 160`）又被 `fwd_g=1.71..2.55 g` 连续 3 次误触发 `retreat_secondary_impact`。
- **修复与关键位置**：
  - [autopilot_core.h](../onboard/autopilot_core.h) / [autopilot_core.c](../onboard/autopilot_core.c)：在非撞击空中阶段（起飞离地后/巡航/搜靶/对准及 `r_fwd >= 0.65 m` 突击前段，且 `cos_tilt >= 0.85, gyro < 3.5 rad/s, imp_g < 4.5 g`）引入**在线自由飞行振动包络跟踪**（`vib_fwd_floor_g` / `vib_tot_floor_g`，快升 `0.18 s` / 慢降 `4.5 s`），`detect_impact_trigger()` 动态要求超底噪净余量（`fwd >= max(cfg, floor+1.80 g)`、`tot >= max(5.20, floor+2.20 g)`、双因子 `tot >= max(2.40, floor+1.40 g) && fwd >= max(0.65, floor+1.15 g)`），离线回放验证 V1 12/12 真实撞击 0 ms 延迟检出、V2 3 次假 `commit_impact` 与 3 次假 `retreat_secondary_impact` 全部归零。
  - [hardware_config.h](../onboard/hardware_config.h) / [cfg/runtime-params.json](../cfg/runtime-params.json) / [tools/real_backend.py](../tools/real_backend.py)：V2 默认 `HARDWARE_IMPACT_FWD_DEFAULT_G = 2.80 g`（V1 保持 `1.00 g`），确保即时空中接管首帧也不被底噪击穿。
- **回归测试**：`onboard/tests/test_autopilot_core.c` → `test_v2_vibration_floor_no_false_impact_and_real_hit_detect`（覆盖旧 `impact_g=1.00` 参数下 V2 振动不误触、V2 真实 `6.0/7.5 g` 撞击立刻检出、V1 安静底噪下 `3.33 g` 边缘撞击照常检出）。
- **设计红线**：
  - `detect_impact_trigger()` 的任何加速度阈值（含双因子组合门限）必须叠加在线自由飞行振动底噪余量，禁止对 2S/高振机架使用写死的 `0.65..1.00 g` 绝对门槛；
  - 在线振动底噪跟踪必须仅在低角速、低倾角、非撞击阶段且 `imp_g < 4.5 g` 时更新，防止真实碰撞污染底噪估计。

---

## Bug #011 · V2 硬撞击触发 `yaw_spin_recovery` + 推墙二次碰撞 + `2047` 满油门电调脱步翻车

- **日期**：2026-12-15（V2 首次 3 次真实撞击装甲板试飞）
- **日志 / 提交**：`work/v2-logs/v2_flight_4.jsonl`（2 次试飞 3 次撞击）+ 飞控 1 kHz 黑盒 `work/v2-logs/bb_v2_4.bbl`（Sess #2 Hit #1/#2、Sess #3 Hit #3）
- **试飞现象**：V2 成功完成 3 次真实撞击（`imp=14.4~14.9 g, fwd=12.7~13.1 g`），其中 Hit #1（冲击角速较温和）57 ms 改平并完整回退复攻；但 Hit #2 与 Hit #3 在撞击后姿态失控翻滚坠地，无法回退进行下一轮。
- **根本原因**（1 kHz 黑盒完整还原三级连锁反应）：
  1. **撞击瞬间 `yaw_spin_recovery` 关断 Roll/Pitch PID 并砸死电机**：Hit #2（`t=31.907s`）与 Hit #3（`t=55.380s`）撞击瞬时偏航角速达 `+768 deg/s`，触发 Betaflight `yaw_spin_recovery=AUTO`，约 25 ms 内将 Roll/Pitch PID 清零（`P=[0,0,-1189], I=[0,0,0]`）并直接输出 `mot=[288, 2047, 2047, 288]`，导致机头无阻尼前栽至 `+14°..+21°`。
  2. **`AP_IMPACT_ARREST` 对前倾撞墙截推偏晚引发二次撞墙**：原 `d_into` 在 `into_base > 0.25 (14.5°)` 才开始缓慢截推，导致 Hit #2（`+24.6°`）与 Hit #3（`+35.0°`）在前 `100 ms` 仍保持 `T=0.95..1.05 N` 悬停推力顶向装甲板，正当机身已开始拉回（`w_y=-3.69 / -1.89 rad/s`）时再次猛撞靶面（`dt=+157 ms, imp=5.42 g` / `dt=+114 ms, imp=10.65 g`）。
  3. **2S 高推重比满油门 `2047` 饱和憋出电调脱步（主致命原因）**：V2 飞控 `motor_output_limit=100` 且重心偏左（悬停 `M2/M3=1250` vs `M0/M1=915`），而 `AP_IMPACT_ARREST` 允许角速率指令高达 `±6.0 rad/s (344 deg/s)` 及最高 `0.88 * f_max = 2.85 N (2.77*mg)` 推力（Hit #3 侧倾 `-51°` 时推到 `2.21 N, sp[3]=798`）。结果 Hit #2 前电机 `M1/M3=2047` 脱步（`vb` 反弹至 `7.83 V`，机头反向前翻 `+778 deg/s` 倒扣）；Hit #3 后左 `M2=2047` 持续 250 ms 彻底脱步停转（`mot=[464,288,2047,464]`、`vb` 弹回空载 `8.09 V` 并每 50 ms 出现单帧 `7.08 V` 电调重启电流脉冲），侧翻 `-68°` 坠地；随后 `t=57.608s` `M2=2047` 再次脱步。
- **修复与关键位置**：
  - [autopilot_core.c](../onboard/autopilot_core.c)（`AP_IMPACT_ARREST`）：① `d_into` 截推起点前移至 `into_base > 0.12 (7°)`、`0.36 (21°)` 达满截推（降至 `0.58 * mg`），杜绝前倾推墙二次撞击；② 救机最大推力封顶 `min(0.88 * f_max, 1.55 * mg / k_hat)`，且严重侧倾 `cos_tilt < 0.65` 下坠保底限幅 `<= 1.10 * mg / k_hat`，为 2S 混控留足 `>= 40%` 姿态纠偏余量；③ 救机角速率上限由 `6.0 / 4.8 / 3.8` 降至 `4.2 / 3.8 / 3.4 rad/s`，防止大阶跃误差把 Betaflight PID 砸死在 `2047`。
  - **飞控侧配套 CLI 建议**（消除 `2047` 硬件脱步与 `yaw_spin_recovery` 断 PID）：`set motor_output_limit = 85`、`set yaw_spin_recovery = OFF`、`set pidsum_limit = 400`、`set pidsum_limit_yaw = 250`、`set iterm_windup = 50`（并尽量将电池右移 5–10 mm 平衡重心）。
- **回归测试**：`onboard/tests/test_autopilot_core.c` → `test_v2_impact_arrest_headroom_and_early_wall_cut`
- **设计红线**：
  - `AP_IMPACT_ARREST` 在高推重比 2S 机型上禁止按 `0.88 * f_max` 直接拉满油门或输出 `> 4.5 rad/s` 大阶跃角速率，必须为电机混控保留充分余量防止 `2047` ESC 脱步；
  - 撞击后机头只要前倾指向靶面 `> 7°`，必须立即削减推力禁止二次推墙。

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
