# RV1103 机载部署

## 2026-11-18：无飞控启动回读时保留相机预览（本地修改，未部署）

删除 `required_snapshot_or_rc_readback_missing` 导致程序直接退出的启动检查。飞控未响应时仍采集相机并发布 Viewer 画面，监督进程不再因此反复重启。控制输出初始化失败时 `output_enabled=0`，不会发送 RC；飞控恢复后需重启服务重新初始化控制输出。原有快照、遥控回读、映射和时效保护继续约束控制输出。

## 2026-11-18：定点控制器 v5（修复安全层同帧覆写水平指令导致的单向平漂 + 水平配平积分）

已取证断电重启后完整保留的 v4 试飞日志（`work/hold-v4-flight-diagnosis-20261118/`，`boot 8624ef42`），并在未ARM、Override关闭状态下部署 v5（`position_hold_version=5`）：
- `drone_shadow` SHA256：`1d7627c4a4089efd9bf23b0e87bed9328fd764475e0d284034aab4a7f9e5c0c0`
- 诊断与部署报告：`work/hold-v5-deployment-20261118/report.md`
- 回滚命令（须先确保未ARM且接管关闭）：
  ```sh
  python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261118-174217/rollback.sh
  ```

### v4 实飞验证与平漂根因
1. **纯 ToF 定高实飞验证通过**：连续 5.90 秒接管中，即使电池压降至 `3.14 V`、`MSP_RAW_IMU` 出现 `-6.99 m/s²` 振动整流，高度全程稳定在 `0.854..1.037 m`（目标 `0.965 m`），航向稳定在 `56.4°..58.2°`。
2. **单向平漂根因**：光流与 `position_hold` 已正确测出漂移并请求 `target_roll=-8.5°`（期望 `RC=1391`），但 `drone_shadow.c` 中等待期自稳分支 `visual_wait_leveling` 在 `position_hold` 之前先执行了一次 `FLIGHT_SAFETY_LEVEL_RECOVERY`，导致同帧第二次调用 `FLIGHT_SAFETY_POSITION_HOLD` 时 `dt=0 ms`，斜率限幅器将水平控制角速度 100% 钳位为 `0°` 水平自稳（实际发出 `sent_rc≈1496`），使飞机保持 `0°` 姿态带着入场初速度匀速平飘。

### v5 修复内容
- **安全层互斥单次调用（`drone_shadow.c`）**：将 `visual_wait_leveling` 移入 `!position_hold_command && !position_hold_failed` 互斥分支，`position_hold` 期间每帧仅调用一次 `FLIGHT_SAFETY_POSITION_HOLD`，水平制动与航向指令完整透传。
- **有界水平配平积分器（`position_hold.c/h`）**：水平环升级为抗饱和 PID（`Kp=1.3, Kv=2.4, Ki=0.25`，积分限幅 `±0.60 m/s²`≈`±3.5°`），自动抵消电池重心偏差与飞控水平零偏。

## 2026-11-18：定点控制器 v4（纯 ToF 抗振运动学定高，已被 v5 替代）

已分析 v3 两次实飞完整日志（`work/hold-v3-flight-diagnosis-20261118/`），并通过 `tools/deploy_onboard.py` 在未ARM、Override关闭状态下部署 v4（`position_hold_version=4`）：
- `drone_shadow` SHA256：`7cae88dcf4e895d59a877884e899c428f07f08881cff8e7dc8cde75032a0460d`
- 诊断、回放对比与部署证据：`work/hold-v4-deployment-20261118/report.md`、`work/hold-v3-flight-diagnosis-20261118/v4_replay_comparison.txt`
- 回滚命令（须先确保未ARM且接管关闭）：
  ```sh
  python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261118-164855/rollback.sh
  ```

### v3 实飞验证结果与冲顶根因
1. **水平光流定点实飞验证通过**：在 v3 第二次试飞（`t=37892..42004 ms`）中，`CW270_DEG_FLIP (enum 8)` + `scale=4.0` + 接管回正使无人机在空中连续稳定悬停 **4.01 秒**，横滚 `-1.9°..+1.1°`、俯仰 `-5.9°..+0.3°`，水平位置保持在 **8 cm 以内**（`ph=(0.00..0.08, -0.05..+0.01) m`）。
2. **向上冲顶根因（飞控 MEMS 加速度计高频振动整流）**：
   - 稳态悬停（`distance_mm=993 mm` 恒定）时，电机振动使 `acc_up` 偏正 `+0.15..+0.50 m/s²`，导致 v3 误估 `vz=+0.10 m/s` 并把高度积分拉低至 `-1.274 m/s²`，引发慢速掉高；
   - 掉高恢复油门一旦超过 `RC≈1760`，高转速桨振使飞控 MEMS Z 轴发生强烈负向削顶整流（`acc_up` 跌至 **`-3.0..-9.24 m/s²`**），在真实 ToF 高度从 `781 mm` 蹿升至 `2887 mm`（真实爬升 `+1.3 m/s`）时，估计器却输出 **`vz=-1.62 m/s`（误判高速下坠）**，将油门死锁在 `RC=1893..1904` 直冲天花板。

### v4 修复要点与验证
- **移除控制环路中的 MEMS 加速度耦合**：`vertical_estimator.c` 改为纯 ToF 抗振运动学估计器（高度低通 `25 ms`、速度差分低通 `60 ms`、帧间恒速外推，`accel_up` 仅保留作日志诊断）；保留 `<200 mm` 近距遮挡剔除（`range_outlier`）与 `≥200 mm` 连续 200 ms/11 帧地形平移 `ground_m`。
- **串级阻尼与压降跟随优化**：调整垂直串级参数 `Kz=2.0`（限速 `[-0.6, +0.8] m/s`）、`Kp=5.0`、`Ki=3.0`；`HoldPrefilter` 仅在平衡悬停态更新 `[-1.5, +2.5] m/s²` 双极性偏置；`0x2002` 电池电压轮询间隔缩短至 `300 ms`。
- **验证**：全套原生/ARM/几何单测通过（含 `-9.2 m/s²` 振动整流闭环下坠恢复回归测试）；v3 真实传感器流离线回放证实 `991 mm` 悬停速度估计 `-0.006 m/s`、`932→1117 mm` 上冲段推力立即由 `1.77 N` 降至 `0.84→0.64 N` 制动；板端 8.08 秒连续保护态检查相机 70.04 Hz、快照 99.99 Hz、光流/测距 48.88 Hz，零错误。仍需新一轮实飞验证闭环定高效果。

## 2026-11-18：定点控制器 v3（光流轴向修正、IMU-ToF垂直融合与接管自稳过渡，已被 v4 替代）

已通过 `tools/deploy_onboard.py` 在未ARM、Override关闭状态下部署到 RV1103 `/oem/drone`：
- `drone_shadow` SHA256：`5312180834f447b5b3810dae7a2e4b4cd4dd5dc0b53a2b47eb0158fcc18d9b92`
- 部署与连续采样证据：`work/hold-v3-deployment-20261118/`（含部署前板端日志备份 `before-drone-flight.jsonl*`）
- 回滚命令（须先确保未ARM且接管关闭）：
  ```sh
  python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261118-160740/rollback.sh
  ```

### 基于实飞日志定位并修复的五项核心问题

1. **光流物理轴向反号（水平正反馈发散根因）**：
   对此前全部 5 次实飞启动（435 条空中有效帧、1649 个姿态重力积分窗口）进行分轴回归分析发现：朝下安装的 MTF-02P 若沿用顶视 `CW90_DEG (enum 2: X'=Y, Y'=-X)`，俯仰/前后轴正确，但横滚/左右轴符号相反（`raw_Y / gyro_X` 实测斜率 `−3.87`，机体右倾右移时估计出左向速度并继续指令右倾）。朝下光流必须使用 INAV `FLIP` 枚举；实飞数据在两轴角速度抵消与倾角速度积分上唯一确认 **`MTF02_CONFIGURED_ALIGNMENT = 8`（`CW270_DEG_FLIP`：`X'=−Y, Y'=−X`）**，比例保持 **`4.0`**。同时 `mtf_link` 改为 `select()` 事件唤醒与微秒级 `flow_delta_us` 计算角速度，消除 1 ms 整毫秒截断带来的约 5% 速度量化噪声。
2. **测距离群点剔除与三阶过阻尼垂直融合（消除 `range_jump` 空中停桨）**：
   移除 v2 单次测距跳变即永久锁存 1800 ms 推力归零的逻辑。`fc_link` 新增 50 Hz `MSP_RAW_IMU (cmd 102)` 读取去重力垂直比力，`vertical_estimator.c` 采用三阶过阻尼互补观测器（`kz=8, kv=12, kb=1.5`，加速度零偏学习范围 `±2.5 m/s²`）：
   - 单帧或短时离群点（如第5次 `932→1096→981 mm`、第7次 `824→116→114→885 mm`）直接剔除（`range_outlier` / `terrain_candidate`），冻结高度积分、依靠惯性预测平滑过渡，恢复后立即无缝回到 `HOLD_TRACKING`。
   - 近距 `<200 mm` 突变永不当作新地面基准；`≥200 mm` 的真实台阶（如飞离桌面）须连续一致满 200 ms 且至少 11 帧才平移 `ground_m`，机体高度目标与垂直速度不跳变。
   - 连续超过 1000 ms 无有效测距时进入 `position_hold_height_uncertain`（保持已学习的悬停偏置推力并回正水平姿态；后续若连续3帧一致有效测距恢复可重同步）。
3. **接管等待期主动自稳与取消定点启动限速**：
   此前切入 AUX4 后等待 300 ms（`target_not_stable`）期间发送开环 `1500/1500/1500`（ACRO零角速度），导致实飞前 300 ms 俯仰失控漂移至 −14°～−19°，且进入定点后又被视觉专用的 `flight_safety` 600 ms / 0.25 rad/s 启动限速卡住而继续漂到 −23.5°。v3 在等待期即启用 `FLIGHT_SAFETY_LEVEL_RECOVERY` 主动自稳回正与偏置悬停推力，且 `FLIGHT_SAFETY_POSITION_HOLD` 直接开放 1.2 rad/s 回正权限（保留 20° 倾角锥安全边界）。
4. **预滤波交接、同次解锁悬停偏置记忆与入场状态澄清**：
   `HoldPrefilter` 在解锁手动飞行期即后台跟踪传感器连续就绪时间、低通垂直/水平速度；空中接管时无需额外盲等 300 ms，采用软高度捕获（`z + clip(0.12*vz)`）与更快推力爬升斜率（`+3.5 / -2.5 N/s`），并在同一次解锁会话内保留已学到的电池压降悬停偏置（上锁即清零）。入场光流未满 300 ms 时明确标记 `flow_not_ready_at_entry`（修复 `flow_stale_or_interval` 误报），待光流连续健康满 300 ms 自动升级进入 `position_hold`。
5. **持久诊断扩容与预览增强**：
   `/userdata/drone-flight.jsonl` 单文件轮转上限由 192 KiB 扩至 384 KiB（双文件共 768 KiB，UBIFS压缩后约占 210 KiB），抑制手动模式视觉闪烁高频刷盘，并记录 `accel_up`、`hold_ground`、`hold_rej`；`live_preview.py` 叠加显示 MTF 测距/质量与定点高度/位移/原因。

### 本次验证与边界

- 原生全套 `make -C onboard all test`、旋转几何测试、ARM 交叉构建通过（含第5/7次真实异常测距序列回放、24组四航向×动力衰减闭环、`+1.2 m/s²` 强振动零偏回归）。
- 板端未ARM保护态连续 8.09 秒采样（`work/hold-v3-deployment-20261118/continuous-verification.json`）：相机 70.05 Hz、策略 69.19 Hz、RC 69.93 Hz、快照 99.95 Hz、比力 50.04 Hz（台架静置 `+0.075 m/s²`）、光流/测距各 48.80 Hz；超时、校验错误与丢帧增量全部为 0，`position_hold_version=3`、`position_hold_alignment=8`。
- **尚未进行 v3 实机飞行验收**：复飞前建议先拆桨连接 `live_preview.py`，离地约 0.5 m 手持前后/左右平移及倾斜机体，复核 `CW270_DEG_FLIP (8)` 下水平速度符号与角速度抵消无误后再装桨试飞。

## 2026-11-17：定点试飞问题修复（控制器 v2，历史记录）

**后续实飞未通过：**最终版七次接管中六次进入测距失效处理；后三次高频日志均明确为`range_jump`。单次测距离群点就永久锁存并减推力的设计过于激进，实际测距恢复后也无法继续定高。另有一次仅定高被当作定点，入场原因被误标为`flow_stale_or_interval`。本段测试通过不代表实际效果已修复。完整证据及日志覆盖范围见`work/hold-v2-flight-diagnosis-20261117/report.md`；本次诊断未再次部署。

针对实际日志中的持续掉高、光流质量轻微下降就退出、测距进入80 mm盲区就立即最低油门，更新了RV1103控制器。比例4、CW90轴向仍使用一次导入的固定值，不再读取飞控的这两个参数。源码入口为`position_hold.c/h`；实际部署及回滚证据见`work/hold-fix-deployment-20261117-final/`，测试与有边界说明的高度输入回放见`work/hold-fix-validation-20261117/`。

最终安装时间23:15:17（北京时间），程序SHA256 `3887d98dc0fe61ce02aaa63a9f37d51f5cbcb88e6c4984241efee48021785685`。最终版安装哈希、未ARM/未接管、运行超过150帧及新状态字段检查通过。此前版本（仅差最终补上的独立300ms光流准入计时）连续11.1秒检查：相机70.04Hz、反馈99.93Hz、光流/测距48.97Hz，新增日志字段有效。最终版后续连续采样时设备连接超时，不能把前一版连续检查冒充最终版检查。未进行新版本飞行。最终备份目录`/root/drone-camera-releases/current-policy-20261117-231504/`恢复的是本轮前一个修复版本；回到本轮修复前原程序应使用`/root/drone-camera-releases/current-policy-20261117-231158/rollback.sh`，先确保未ARM/接管关闭。

- 定高采用高度→垂直速度→加速度闭环。速度目标限−0.5～+1.0 m/s，速度P=6、I=4，积分为限±4 m/s²的悬停偏差补偿；总加速度修正限−4～+6 m/s²，推力变化限1.5 N/s，并按模型电压推力上限限制和抑制积分饱和。积分只在新测距到达时更新。仍依赖现有推力换算，不能称已完成实物动力标定。
- 水平估计按光流接收积分窗口对gyro历史作时间平均（尾部外推最多25 ms），使用倾角修正高度；速度按60 ms时间常数滤波，只有新光流更新位置。位置/速度增益1.2/2.2，水平加速度1 m/s²和倾角8°限制保留。模块没有时间戳，物理传输时延和轴向仍需独立验证。
- 光流不合格时进入`position_hold_flow_grace`，不积分无效光流、回正姿态并保留测距定高。200 ms以内恢复可继续原参考点；持续200 ms则锁定`position_hold_altitude_only`，仅定高和航向、水平会漂移，不自动重锁位置。初次进入时测距连续健康300 ms但光流未连续健康300 ms，也进入仅定高。切回手动再接管可重置，稳定目标可按原规则恢复视觉。
- 已进入后的测距失效、跳变或小于80 mm进入`position_hold_range_grace`：保留最后推力并回正200 ms，然后在1800 ms内渐降到零，最终`position_hold_stopped`。测距恢复或目标出现不会中途重新升推力，需切回手动重置。这是有时限的失效处理，**不是可靠的自动降落**；没有可靠高度时不能保证落地过程。首次进入仍需要80～6000 mm有效测距，不会自动起飞。
- ARM/Override/FAILSAFE、电池、姿态、相机和映射等硬门禁仍优先；无有效姿态或硬门禁故障不使用上述传感器退化容错。

持久记录新增`hold_reason`、`hold_vertical=[目标高度,当前高度,垂直速度,悬停偏差加速度,命令推力]`、`hold_limited`、光流间隔和测距年龄。状态增加`position_hold_version=2`、模式、原因、悬停偏差和退化锁存。已覆盖真实输出映射下质量89、光流断流、测距79 mm、恢复后不重启，以及四航向×六种动力有效率的24组30秒简化动力学测试（含60 ms响应及固定水平扰动）；最大24%突发动力下降测试从0.8 m最低降至约0.60 m后恢复。这些结果不保证低高度或更严重动力故障下的实机效果。

## 2026-11-17 22:21：远距离与空画面检测负载优化

中心检测的颜色分类并入完整灯条首次扫描，ARM NEON批量分类，无紫色候选跳过中心搜索；每帧仍独立识别，不把旧坐标作为新检测。状态新增转换/检测独立耗时。程序SHA256为`cbefaab67a2c847d13965658b6272bda7b61ac810c72adcab33df78d9a15196f`，部署门禁和哈希校验通过。备份回滚目录`/root/drone-camera-releases/current-policy-20261117-222042/`；记录`work/point-target-live-20261117/deployment-fused/`。

同图板端CPU对照显示远处检测6.58→4.75 ms、无目标天花板7.60→4.57 ms，检测结果/坐标一致；全套原生测试、旋转几何和ARM构建通过。带每8帧Viewer、未ARM/接管关闭的14.14秒空画面检查：相机70.08 Hz、策略69.37 Hz、反馈99.99 Hz，整帧处理平均10.58 ms，零新增采集丢帧/通信错误。用户反馈的远距离稳定性仍未重新验证；此前固定40帧回放不能代表连续实物效果。测试中曾因一次上传多张图到内存盘造成OOM、策略被系统终止，已清理测试文件并确认监督恢复；之后性能对照每次仅保留一张图，最终运行校验通过。完整证据见`work/point-target-live-20261117/fused-report.md`。

## 2026-11-17 21:24：远距离黑板中心模式已部署

完整灯条检测失败时，使用两处紫色亮斑及中间黑板暗区定位中心；输出`target_point_only=1`，Viewer只画中心点。s55仍需要距离，中心模式按135 mm板宽粗估，标记`camera_range_source=board_width_coarse`；板面倾斜可造成距离高估。具体条件见[视觉说明](../docs/vision.md)。

通过`tools/deploy_onboard.py`完成未ARM/接管关闭门禁、备份、安装及哈希校验，保留原相机授权。程序SHA256为`2821be8d19983cb09f81ebc4cbdcde39295333340151d10cf59027af0aff71e1`。原生全套测试、360组合成中心检测、308组旋转几何及7张历史实拍回归、ARM构建通过。带Viewer约13秒运行检查：相机69.28 Hz、策略65.46 Hz、RC65.31 Hz、反馈100.02 Hz、MTF光流/测距各48.91 Hz；通信错误和采集丢帧计数无新增，单一策略进程持续运行，`armed=0`、`override_active=0`、`control_state=fc_failsafe`。采样期间没有有效目标，未验证4米以上实际识别率或闭环飞行。

证据与回滚命令见`work/point-target-deployment-20261117-final/deployment.json`，持续运行检查见同目录`verification.json`。板端备份位于`/root/drone-camera-releases/current-policy-20261117-212440/`。本次部署前板端已为相同程序哈希，因此本次`rollback.sh`恢复同版本；前一版本备份记录见下方21:21部署条目。

## 2026-11-17 21:41：现场暗背景与分离灯芯修正

用户现场画面中两灯中心约相距25像素，紫色边缘只有少数色度单元，且黑板下方背景同样很暗。原中心模式在40帧中仅命中7帧。修正版把白色核心和相邻紫色单元并为亮斑，并允许单侧连续外缘确认黑板；40帧回放命中40帧，中心抖动约1像素。板端更新程序SHA256为`bd7324e99f04038d36b70cfa914c9316eb8da9f3444da5bfd3e72e394ed9d0d8`；现场同帧已观测到`target_point_only=1`、`camera_range_source=board_width_coarse`、距离约4.43 m。部署记录见`work/point-target-live-20261117/deployment/`，回滚目录为`/root/drone-camera-releases/current-policy-20261117-214117/`。当前未ARM，未进行闭环飞行验证。

## MTF02P MSP 读取与水平保持（UART3 已启用）

2026-11-17 21:21，MSPv2 接收器已部署到 RV1103 `/oem/drone`。UART3 `/dev/ttyS3` 已通过 overlay 启用，MMIO `0xFF4D0000`；开机脚本 `/etc/init.d/S99droneuart` 调用 `/oem/drone/load_uart3.sh`。UART4 `/dev/ttyS4` 用于飞控通信。部署备份及回滚脚本位于 `/root/drone-camera-releases/current-policy-20261117-212049/`，执行 `python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261117-212049/rollback.sh` 可恢复此次部署前版本。

板端抓包证实模块当前已输出原生 MSPv2 `$X<`，无需修改模块设置或握手。驱动使用 115200/8N1，只接收 `0x1F01` 测距（quality + int32 mm）与 `0x1F02` 光流（quality + int32 motionX/Y），验证 CRC8-DVB-S2 和载荷长度。未支持 MSPv2-over-v1 封装或 Micolink。官方协议模式说明见 [MTF-02/02P 手册](https://micoair.com/en/docs/sensors/sensors/mtf-02-02p-sensors)，载荷定义参考本仓 `inav-g4alt/src/main/msp/msp_protocol_v2_sensor_msg.h`。

连续 12 秒检查中，光流和测距各约 48.9 Hz，12 次状态采样均 `mtf_valid=1`，累计 5034 帧，CRC、格式及 I/O 错误均为 0。距离 20 mm，光流 X/Y 为 0，质量约 67/255，测距质量 255；当前距离和光流质量不足以进入定点。相机约 70 FPS，`armed=0`、`override_active=0`、`control_state=fc_failsafe`。证据和二进制 SHA 见 `work/mtf-msp-deployment-20261117/`，原始 UART 抓包为 `work/mtf-uart3.bin`。本次验证通信与保护态运行，未进行解锁、接管、电机测试或飞行。

MSP 光流原始值为积分计数，与原 Micolink 的单位不同。2026-11-17 通过一次只读 MSP 参数读取取得飞控已有配置：`opflow_scale=4`（counts/degree）、`align_opflow=2`（INAV `CW90_DEG`，X′=Y、Y′=−X），记录在 `work/opflow-import-20261117/fc-readback.txt`，并固化到 `onboard/mtf02.h`。服务启动不再访问飞控读取这两个参数；`--mtf-flow-scale` 和 `--mtf-alignment` 仅用于显式诊断覆盖。按 INAV 公式 `motion / (scale * dt_s) * pi/180` 转为 rad/s。MSP 消息无时间戳、序号，dt 使用独立串口线程的接收间隔估计，仍受主机调度和串口传输时延影响；首帧、同一次读取中的批量光流帧、超过 100 ms 的间隔拒绝用于控制。光流和测距分别检查新鲜度，单一路更新不会掩盖另一路断流。`mtf_valid` 表示数据完整且新鲜，控制器还会检查距离、测距质量、光流质量和估计速度。

控制器用距离将光流角速度转成水平速度，并进行 gyro 补偿、航向变换和位置积分。`--mtf-rotation-deg` 设置安装方向，`--mtf-device` 设置端口。状态记录原始光流、两类帧计数、独立数据年龄、采样间隔、换算比例及 rad/s。当前比例、轴向、旋转补偿符号仍需实物标定，不能用通信通过替代定点效果验证。

### 无目标自动定点（位置、高度、航向）

接管后，即使本次从未看见目标，也可进入 RV1103 自主定点。要求已解锁、MSP override 开启、ANGLE/HORIZON 关闭，且飞控快照、电池、RC映射、相机和其它现有门禁正常。连续无有效目标100 ms且测距连续健康300 ms后，锁定离地高度和航向；光流也连续健康300 ms时同时锁定水平位置原点，否则明确进入仅定高。程序不会主动解锁或自动起飞。当前v2退化模式和参数以上方修复说明为准，以下为最初部署的设计记录。

- 水平：使用一次导入并固化的 INAV `CW90_DEG`（enum 2）轴向，将原始光流变换到机体系，再减 gyro，结合距离估计速度；随后按 INAV 航向约定转为局部北/东坐标并积分位置。额外安装角由 `--mtf-rotation-deg` 指定。位置/速度反馈产生倾角，再由飞控姿态和角速度反馈产生限幅速率命令。航向保持按 INAV heading 与 gyro Z 的相反符号处理。
- 高度：斜距乘 `cos(roll)*cos(pitch)` 获得离地高度；独立的测距时间戳驱动垂直速度低通与有界积分。高度误差、垂直速度与积分产生 ±2 m/s² 的垂直修正，结合重量和倾角补偿得到推力，经现有实时电压映射转成油门。不会固定沿用丢标前的油门；安全层允许定高控制输出低于悬停推力。
- 恢复：目标连续至少 5 帧且 RAW 下持续至少 160 ms 有效，健康定点自动退出并清除视觉丢标锁存，恢复视觉控制；短暂目标闪现不改变锁定点。
- 故障：测距或光流超过 100 ms、质量/距离不合格、姿态无效、倾角超过 30°、测距突跳或控制输出异常，退出定点。已经启动的定点发生传感器故障会锁存，避免断流恢复后悄悄换一个锁定点；手动/接管会话切换重置状态。初始一直不满足条件时，最多保留原 500 ms 视觉恢复窗口，之后报告 `position_hold_not_ready`。保护仍为中立方向与最低油门，不是自动降落。

准入要求：距离 80–6000 mm、测距质量非零、光流质量至少 90/255、估计速度不超过 7 m/s；水平加速度上限 1 m/s²、期望倾角 ±8°，继续经过原速率/倾角安全层。状态文件增加 `position_hold_ready`、目标/当前高度、垂直速度、推力和目标航向；激活时 `control_state=position_hold`。

UART3 的 `mtf_link` 独立线程每约 1 ms 读取，消除原 70 FPS 相机轮询带来的 14/28 ms 光流间隔跳变。没有传感器时间戳，仍采用主机接收间隔，不能认为时延精确同步；批量帧、首帧和超时检查保留。

定点是短时相对位置保持：水平积分会漂移，测距高度相对当前地面/障碍物，要求下方表面连续且有足够纹理和光照。比例和轴向已按飞控存量参数导入；gyro 补偿、推力模型与闭环增益仍需实物标定。已通过单测和简化动力学闭环测试，不等同于真实悬停验收。

最新部署：2026-11-17T22:04:42+08:00，备份 `/root/drone-camera-releases/current-policy-20261117-220423`，回滚 `python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261117-220423/rollback.sh`。本次固化比例4和CW90轴向，最终 `drone_shadow` SHA-256 `b795b002aa6711cbef175efd64313a2b79896b82b6056963a6fdee697e78274f`。连续8秒验证见 `work/opflow-config-deployment-20261117-final/verification.json`：光流/测距各约48.82 Hz，PID稳定，CRC/格式/I/O错误均为0，`armed=0`、`override_active=0`。执行 `make -C onboard all test`、`make -C onboard arm` 均通过；本次仅在未解锁、未接管下部署和读状态，未飞行。

## 2026-11-17 丢标修复候选（部署前设计记录）

2026-11-17按用户要求改为新固件专用：姿态与gyro合并反馈目标100 Hz，策略与RC目标70 Hz。独立UART线程按10 ms请求，不受70 FPS相机阻塞；MSPv2 0x2F30协议v2必须回显请求编号，并提供FC时钟及两类样本年龄，允许有界流水请求。移除旧遥测轮询/回退，缺少新接口启动时拒绝输出，运行中超过60 ms没有有效新快照即保护。BETAFPVG473串口任务250 Hz、低优先级，每次每端口一条命令；保留PID/ARM/配置结构。权重、检测器、K/D及原授权不变；gyro对齐、600 ms渐入、1.2 rad/s限速、RAW/20°预测约束及500 ms回正/超时锁定继续保留。尚未刷入或实飞，板端当前仍旧版且Override=1。报告见[100/70修复报告](../artifacts/feedback-100hz-control-70hz-20261117/report.md)。


## 2026-11-16 22:17：策略方向核对与并行Viewer（当前）

用户确认Viewer rotation0画面正向，且飞控报告机体近水平；正向RAW图像的去畸变射线与训练契约同向。21:58依据错误倒装假设加入的180°策略变换已撤销，当前`CAMERA_SENSOR_ROLL_DEG=0`，`policy_uv=sensor_uv`。u相对光轴向右为正，v向上为正；机体系为FLU（前、左、上），仍做14°上仰变换。K/D、检测器、s55权重及120 ms窗口不变。Viewer默认0°、网页按钮或`--rotation 180`切换显示；显示旋转不参与策略输入。此修正不能反推更早试飞丢标的原因。

```sh
# 默认并行模式，打开和关闭均不停止策略
python3 tools/live_preview.py --port 8765 --every 8
# 只测Viewer生命周期，不做TERM/STOP恢复测试
python3 tools/test_board_runtime.py --viewer-only --out artifacts/new-viewer-check
```

策略独占相机/UART，把同帧NV12及调试字段发布到`/tmp/drone-viewer.shm`；只读relay经SSH转发。默认传320×240、电脑放大到640×480，识别保持原640×480。画面含ARM/接管/FAILSAFE/ANGLE、保护原因、几何/丢标/容错、RAW与策略uv、实际发送和建议RC、遥测帧龄及电压。`Sent R/P/T/Y`与`Plan R/P/Y/T`顺序不同。校准使用显式`--mode shadow`或未解锁时`--full-resolution`。更多见[视觉说明](../docs/vision.md#预览)。

独立`flight_recorder_worker`写`/userdata/drone-flight.jsonl`和`.1`，每份最多192 KiB；记录启动基线、ARM/接管时10 Hz采样和状态变化。含boot ID、原始几何、策略uv、丢标时长、姿态、电压和已发送RC。非阻塞提交，磁盘错误只关闭诊断；状态有`flight_recorder_active/submitted/dropped`。约1秒同步，断电可丢最后约1秒，未做断电测试；这不是图像录像，空间有限会覆盖最老记录。`/tmp`日志仍会在重启后丢失，落地后应及时取证。

最终安装22:17:05完成，未ARM/Override关闭，原相机授权保留。策略CFS nice−10、relay+10（非实时FIFO），状态`camera_sensor_roll_deg=0`、`policy_nice=-10`、recorder/viewer发布正常。真实同帧策略与RAW uv均(+0.1205,−0.3972)，native C机体FLU射线约(+0.45854,−0.04643,+0.02561)m，与独立矩阵计算一致；正向画面右侧目标得到body-y负（右）方向。

默认Viewer并行11.84秒台架6/6目标有效：相机/策略70.04 Hz、RC发送/确认69.59 Hz，零采集丢帧/通信错误；系统CPU均值94.20%、可用内存最低11076 KiB。未ARM/未接管，不是最坏场景或实飞验证。Viewer开/关同PID验证通过；27方向、256射线、原生/ARM、旋转几何、时序回归通过。

证据与边界见[`方向报告`](../artifacts/s55-policy-direction-20261116/report.md)；程序SHA256为`28dbbb0a4fd3e12a3d7da71ff4b91b039c4faf30b2cd6460d017202577ff3ee3`。本次备份回滚（先未ARM并关闭接管）：

```sh
python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261116-221653/rollback.sh
```

注意该备份恢复的是先前错误180°方向版，仅用于安装故障恢复，不能当方向正确的飞行版本。21:58并行Viewer/记录器历史安装及显示修正证据另存`artifacts/s55-target-loss-20261116-211813/`。

以下为历史改动及其安装证据；当前部署以上述记录为准。

## 2026-11-16 19:32：短时丢标窗口

针对用户报告“丢标后油门变为0”，已安装120 ms有界容错。初次获取仍需连续5帧，RAW模式还需160 ms；只有获取成功、且程序确实成功发送过有效目标下的策略动作后，丢检窗口才可生效。短时丢检期间`control_state=policy_coasting`，继续s55推理，输入仍为`valid=0`及真实丢标年龄，保留最新有效几何；不会把旧图像伪装为当前检测，也不固定或抬高油门。窗口内恢复检测不再额外等待160 ms。超过120 ms仍最低油门，恢复前重新满足初次获取条件；此改动没有解决持续离开视野，也不是悬停或自动降落。模式/ARM/FAILSAFE切换、遥测/电压/标定/几何错误均不享受容错。默认保护优先报告非视觉硬故障。

新增`target_loss_ms`（从最后有效测量处理起的毫秒，尚未见过目标为−1）、`target_coasting`及状态中的`target_loss_grace_ms=120`。19:32:45安装时未ARM/接管关闭，原相机授权保留，服务恢复运行。回归和ARM构建通过；未做新版本实际接管或飞行验证。试飞后设备已重启，当前抓取日志不含用户报告的飞行，无法判断真实丢标时长或图像原因。落地后仍建议保留板端供电并先保存日志；21:58版本另增加上述有界持久记录。

证据`artifacts/s55-target-loss-20261116-192541/`；回滚（先未ARM并关闭接管）：

```sh
python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261116-193238/rollback.sh
```

## 2026-11-16：用户授权s55相机策略输出

用户确认退出行为已通过，并明确授权已接受的RAW640模型用于s55实际策略输出；不重复相机标定。独立授权文件`cfg/camera-policy-approval-raw640-s55.txt`绑定RAW10/640×480、编译内参契约SHA和s55策略身份，通过`--camera-policy-approval`加载。当前模型仍保留`bench`来源标签；`camera_policy_approved=1`、`camera_calibrated=1`表示授权已经生效，不表示新增飞行验收。没有授权文件时仍保护，文件错误或不匹配时拒绝启动。原目标稳定性、遥测、模式、FAILSAFE、电压和动作映射检查保留。

19:06:49已部署并确认s55推理有效、授权生效、未ARM、Override关闭、服务恢复运行。相机约70 FPS，RC约69 Hz；当时0.67 V/0S且无目标，未做实际接管/电机测试。安装证据`artifacts/s55-camera-policy-approval-20261116/deployment/`；回滚命令（须先未解锁并关闭接管）：

```sh
python3 tools/board_ssh.py /root/drone-camera-releases/current-policy-20261116-190641/rollback.sh
```

授权安装入口为`python3 tools/deploy_onboard.py --approve-camera-policy`；普通更新保留既有授权。部署先检查未ARM/接管关闭，停止服务后独占UART只读复核，备份程序、配置和原授权，校验相机及上传哈希，失败自动回滚。回滚会移除本次新增的授权并恢复旧版本。日志在状态变化时立即记录，增加`camera_policy_approved/armed/override_active/angle_active/fc_failsafe/sent_rc`；`proposal_rc`仍只表示建议值，`sent_rc`是映射后的物理通道顺序。

以下2026-11-15及更早章节的“bench阻止输出”描述为当时状态。当前相机授权以上述状态为准，其余建模和飞行限制仍适用。

## 当前110 g／14°时序策略接入（2026-11-15）

用户要求检测器不变，本轮未修改`vision.c/h`和`raw10.c/h`。板端当前策略为`hw110_14deg_lamp56_temporal_s55_r5`，权重精确来自`runs/hw110_14deg_lamp56_20261115_s55/candidate/policy.h`。相机射线按14°上仰旋转；当前配置与权重哈希见`cfg/current-policy.json`。新硬件标签重新采集，按SEL1234/n512选round5，正式三测试种子成功2530/6144（41.18%），属于仿真。42维原始观测经`t−2/4/8/16/32`个30 Hz周期的历史编码为142维；机载`flight_policy.c`在ARM、Override、FAILSAFE状态切换或超过250 ms时间间隔时重置两层历史。初始化质量110 g，法向/quad屏蔽、aspect固定1、k_hat固定1，保持候选观测契约。

`flight_control.c`使用`thrust_map.h`将牛顿推力按实时电池电压转换为接收机油门，并把电压饱和后的牛顿归一化动作写回成功发送动作的历史；角速度历史使用离散PWM正向计算的实际命令。MSP2_INAV_ANALOG提供0.01 V电压和电池节数，数据超过1500 ms、非1S或电压不在2.5–4.5 V合理范围内时阻止策略输出。该范围仅为读数合理性检查，日志标定支持仍只有3.04–3.41 V及RC1588–1776；未测延拓保留。

程序每秒回读MSP_RC_TUNING、MSP_RC_DEADBAND和MSP2_INAV_RATE_DYNAMICS，按iNAV 10静态死区/expo整数曲线反算最接近的PWM，包含iNAV进入PID前的yaw反号。当前现场回读expo/yaw expo=80、rates=70/70/60、deadband/yaw deadband=2、rate dynamics=100/100/10/10/0/0。配置超过3秒或启用非平凡rate dynamics时阻止策略输出；不修改飞控EEPROM。源码公式和离散正向独立回归已检查，用户已报告完成拆桨物理轴向检查；真实角速度闭环响应仍无独立测量。参考源码来自`maintenance-10.x`，未取得板端短哈希`7e2d65a5`的公开源码，不能称已完成定制固件逐行匹配。

状态新增`policy_id/input_dim/valid`、`mass_kg`、`camera_tilt_deg`、`history_resets`、电池/映射状态、配置回读、`armed`和诊断`proposal_rc`。日志增加单调采集时间戳、成功RC发送时戳和处理耗时；V4L2时间戳有效且帧龄超过250 ms时拒绝输出。时间戳目前不能代替曝光到电机的完整延迟测量。RAW和NV12都要求当前模式内参，不能通过切NV12绕开标定。

已通过256组s44前向回归（最大误差1.118e-6）、MSPv2电压/配置解码、非线性映射/饱和、会话重置、70 Hz Python/C历史一致性、ARM构建，以及板端TERM退出/STOP卡死恢复、640预览退出恢复单一进程。原始部署、回滚路径和负载证据在`artifacts/onboard-adaptation-20261113/`。上述s44验证为历史记录。2026-11-15 00:30:16完成最终受保护台架部署：`hw110_14deg_lamp56_temporal_s55_r5`、`camera_tilt_deg=14.0`、`mass_kg=0.110`、`policy_valid=1`、模型加载成功。`camera_model_stage=bench`、`camera_calibrated=0`，未ARM、未接管、未飞；部署前服务停止，验证后恢复停止。回滚目录`/root/drone-camera-releases/current-policy-20261115-003011/`，证据`artifacts/hw110-14deg-lamp56-20261115/deployment-20261115-003011/`。

重建后的台架更新入口为`python3 tools/deploy_onboard.py`；它先确认Override关闭，停止服务后独占UART只读确认未ARM，保存板端原文件、核对上传哈希，失败自动回滚，不改驱动/内参/飞控配置。

已安装到 Luckfox Pico Mini `/oem/drone`，开机启动受保护的 `policy` 服务。
2026-11-13 已将SC3336 640×480 RAW10／约70 FPS设为开机默认，使用NEON优化的转换/检测；策略与RC约69 Hz。测试边界、内参配置和回退见[相机高速模式记录](../docs/camera-120fps.md)。
视觉目标为宽 135 mm、高 125 mm 黑板，两侧紫白灯条长 56 mm、竖直居中。
检测轮廓随相机 roll 旋转；外框由灯条几何推算，仍为 `quad_ok=0`，没有把估计外框伪装成真实四边姿态测量。

## AUX4 模式

| AUX4 数值 | 飞控模式 |
|---|---|
| 900 ≤ AUX4 < 1800 | ANGLE；MSP RC Override 关闭 |
| 1800 ≤ AUX4 < 2100 | MSP RC Override；ANGLE 关闭 |

已移除 AUX2 的旧 Override 绑定，ARM 与其他模式保持原样。
`msp_override_channels=15`，只覆盖四个主通道；AUX4 和 ARM 仍由接收机控制。
配置已保存 EEPROM，飞控重启后回读一致。遥控器实际切换测试按用户要求跳过。

## 输出保护与状态

以下为部署前的源码说明；实际安装状态以上方2026-11-17部署记录为准。策略初次获取仍需连续5帧（RAW另需连续160 ms）及相机批准，取得目标并成功发出动作后，允许500 ms有界回正/阻尼恢复；超时锁定，模式会话切换才能重新获取。原电压/映射/模式保护继续生效。

新固件MSPv2 0x2F30 v2同时提供姿态和gyro，每秒100次独立查询；旧MSP_ATTITUDE/MSP_RAW_IMU回复不用于控制。有效快照年龄不得超过60 ms，姿态≤200 ms、gyro≤150 ms，模式≤750 ms；Override开启、无FAILSAFE/ANGLE冲突及当前相机批准仍是输出条件。程序不会ARM；AUX通道保持接收机读数。保护输出为中立角速度和最低油门，500 ms恢复使用模型mg/cos推力，没有高度闭环。

默认`--policy-hz 70 --rc-hz 70`，每张新图最多计算/发送一次，不补发过时动作，实际控制上限受相机和CPU影响。UART线程单独接收/请求，所有写操作通过同一互斥锁，不和主线程争读。32个gyro样本完整传给旋转对齐，100 Hz与70 Hz之间的样本不会被遗漏。状态记录`attitude_rx_hz/gyro_rx_hz/rc_tx_hz/rc_ack_hz`和请求超时、错过调度、实际最大迟到等指标，目标频率不等于实际飞控或电机带宽。

115200/8N1全双工下，100×13+70×22+慢查询约2906 B/s上行，100×45+70×6+慢回复约5120 B/s下行；100+70+10=180命令/s，低于250 Hz串口任务名义预算。该预算需要在真飞控负载下核验；100 Hz是机载反馈目标，70 Hz是外部控制目标。部署工具要求未ARM/Override关闭，并只读确认新版状态接口；本次已通过这些门禁完成运行时安装。

在 WSL 项目目录执行：

```sh
python3 tools/board_ssh.py /oem/drone/status_policy.sh
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
python3 tools/board_ssh.py /oem/drone/start_policy.sh
```

状态包括 `control_state`、`fc_failsafe`、`override_active`、`angle_active`、`target_valid`、遥测年龄、发送/确认计数以及 `sent_rc`（物理输入通道顺序）。`output_enabled=1` 仅表示串口输出就绪；必须同时看 `control_state=policy_active` 才表示策略动作获准。

```sh
python3 tools/live_preview.py --port 8765 --every 4
```

浏览器打开 http://127.0.0.1:8765/。预览会暂停常驻服务，Ctrl+C 退出后恢复；相机只由一个进程占用。

## 自启与恢复

`/etc/init.d/S99droneuart` 配置 UART4；`S99zdronepolicy` 启动 `policy_supervisor.sh`。
监督进程发现运行程序退出，或状态帧号连续约 10 秒不推进时，清理并重新启动。
启动会停止厂商rkipc，选择SC3336 640×480 / VBLANK34模式，用`/dev/video0`三个mmap缓冲取RAW10帧并转NV12。不经ISP。RAW模式内参缺失时`camera_calibrated=0`，保护逻辑拒绝策略动作，日志中的距离/动作仅供诊断。
运行日志 `/tmp/drone-policy.log` 按 1 MiB 轮转；状态 `/tmp/drone-policy.status` 每秒刷新；监督日志 `/tmp/drone-supervisor.log`。
服务不依赖 SSH 会话，重启 RV1103 后会重新启动。

## 本轮验证

- 原视觉样例、灯条拒错样例、实际 gyro 解码、动态模式编号映射和全部输出保护测试通过。
- C 策略对照 256 个 golden 输入，最大绝对误差 8.047e-7。
- 常驻进程稳定性、RC 确认计数、新鲜遥测和零通信错误检查通过。
- 主程序 TERM 退出恢复、STOP 卡死后监督恢复通过。
- 实时预览首帧、暂停服务、退出恢复单一捕获进程通过。
- 飞控 EEPROM 重启保存、RV1103 实际重启、UART4/相机/策略自启通过。

## 尚需完成的飞行适配

本轮完成的是**台架部署**，不代表可以接电机飞行。以下有实际缺口：

1. 用户已报告拆桨AUX4模式/失联检查完成；空中人工夺回、穿门后交接仍未验证。无接收机信号时保持`fc_failsafe`。
2. 已接入iNAV当前expo/rates/死区的非线性反算；用户已报告三轴物理方向正确；定制固件与参考公式的一致性及真实角速度闭环仍无独立实测。
3. 已接入110 g和日志局部电压推力逆映射；最大推力2.8 N、支持区间外延拓和执行器响应仍需实测。k_hat保持1，s44不需要在线估计特征。
4. 14°机载观测、RAW640标定投影、新标签训练和三测试种子评估已完成。`policy_hardware_matches`拒绝缺少元数据或角度/质量/相机与目标几何不匹配的权重。相机bench保护保留；41.18%仿真成绩仍以碰撞失败为主，不能作为自主飞行批准。参见[硬件标定操作手册](../docs/hardware-calibration.md)。
5. 识别目标是实心黑板，策略训练任务是穿过 140×140 mm 门框；黑板只能用于台架识别与控制链路测试。
6. 当前640相机约70 FPS，推理与RC约68 Hz；动作历史保持33.3 ms物理间隔。采集/处理/发送时戳已记录，曝光到实际控制响应的总延迟仍需同步事件测量。
7. 丢目标仍立即中立方向、最低油门；尚未建立经过实物验证的穿越后退出/交接行为，不将仿真无碰撞穿过门平面等同完整飞行任务。

视觉算法与回归范围见 [docs/vision.md](../docs/vision.md)。

## 重建

```sh
cd onboard
make all test
make arm
```

编译产物统一输出到 `build/native/` 和 `build/arm/`。默认工具链位于项目 `.toolchains/`；`ARM_CC` 可覆盖交叉编译器路径。`fc_setup` 默认为只读检查；`--apply-aux4` 仅修改已授权的模式范围并保存，拒绝在已解锁状态修改；`--reboot` 也检查未解锁。
它必须在策略/预览停止后使用，避免多个进程同时占用 UART。

## 当前640默认与回退

源码默认VISION_WIDTH/HEIGHT为640/480；真实相机使用CIF RAW10、stride1024、三个mmap缓冲、曝光70、增益284、VBLANK34。`camera_width`/`camera_height`在状态文件中报告实际编译尺寸。服务/预览共享准备脚本，厂商rkipc正常退出最多等待15秒。预览每4帧发送一次，理论约17.5FPS；桌面接收器同时识别旧320与新640的帧长度。

当前模式标定文件为`/oem/drone/camera_intrinsics_raw10_640x480`（一行fx fy cx cy，像素单位）；NV12使用`camera_intrinsics_nv12_640x480`。旧的无尺寸文件不会自动读取。没有640标定文件时保持camera_calibrated=0，不能填猜测内参放开输出。权重、目标几何和阈值沿用既有配置；穿框/飞行适配未完成。

2026-11-14新增`--camera-model PATH`和模式/尺寸匹配的`camera_model_*_640x480`，文本包含`DRONE_CAMERA_V1`版本、RAW/NV12模式、尺寸、`bench`阶段以及OpenCV顺序的K/D参数。新配置脚本优先加载模型，文件错误拒绝启动；不存在才查旧四参数文件。bench逆投影重算灯条端点与中心射线，但始终保持`camera_calibrated=0`，不能批准策略输出。用户接受当前51张图模型及棋盘/灯条距离复核结果后，22:58已完成板端台架安装。常驻服务和重开预览都确认`camera_model_loaded=1`、`camera_geometry_valid=1`及实时`camera_range_m`；加载成功不以bench的`camera_calibrated`判断。证据`artifacts/hardware-calibration/deployment-20261114-225824/`，备份/回滚在板端`/root/drone-camera-releases/camera-model-20261114-225824/`。原跨批误差和输出保护保留，详细步骤见[标定手册第4节](../docs/hardware-calibration.md#4-仅在台架安装内参并复核距离)。

原320二进制、模块、配置和启动脚本保留在板端`/oem/drone/releases/vga70-20261113/previous/`。如需回退，在WSL执行`python3 tools/board_ssh.py /oem/drone/releases/vga70-20261113/rollback.sh`，脚本恢复整组旧文件并重启；不要在线rmmod/unbind传感器。部署和两次重启/预览恢复证据见`artifacts/camera-resolution-20261113/default-deployment/`。常驻采集中不要额外打开`/dev/video0`执行格式查询，本次曾紧随该操作出现CIF缓冲告警，停止/重新启动相机服务后消失；读状态文件获取尺寸。
