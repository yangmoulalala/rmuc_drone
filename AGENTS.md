# 协作约定与当前事实

更新：2026-11-13。先读根目录 [README.md](README.md)，按工作范围阅读相应文档。

## 目录职责

- `sim/`、`train/`：训练与仿真；`cfg/tuned.json` 为正式实验配置。
- `onboard/`：实际部署源码、权重、服务脚本、回归样本；`onboard/build/` 为可重建产物。
- `tools/`：开发机工具；保留用户入口 `tools/live_preview.py`、`tools/board_ssh.py`。
- `docs/`：每个主题只有一份当前说明。研究结论见 `docs/research-notes.md`。
- `runs/`：历史模型和实验记录，不能按“旧文件”批量删除。
- `.venv/`、`.toolchains/`：本地依赖，忽略版本管理。

旧 `deploy/` 已由用户删除，不要恢复。旧调试脚本、备份与临时采样已移到项目外归档，位置记录在 `docs/cleanup.md`；不得在运行路径引用归档材料。

## 机载部署事实

- 2026-11-13 19:18最新接入：用户要求检测器不变，`vision.c/h`、`raw10.c/h`本轮未修改。`onboard/policy.h`已精确替换为`runs/hw109_temporal_20261113_s44/candidate/policy.h`，142维时序s44/r12；`flight_policy.c`编码并按ARM/Override/FAILSAFE变化或>250 ms间隔重置历史；初始化109 g，quad/normal与k_hat屏蔽，aspect固定1。旧60 g权重精确匹配和“未部署”段落均为本次之前的历史事实。
- `flight_control.c`已接入候选电压推力逆映射、饱和后牛顿动作历史及整数PWM角速度反算；回读MSP2电压/节数、RC_TUNING、RC_DEADBAND、RATE_DYNAMICS。当前expo80/yaw expo80、rates70/70/60、死区2/2，yaw遵循iNAV进入PID前反号。物理轴向和响应仍未验证；公式参考maintenance-10.x，板端7e2d65a5公开源码未取到。电压>1500 ms、profile>3000 ms、非1S/2.5–4.5 V或非平凡rate dynamics均拦截。RAW及NV12都须当前模式内参；有效V4L2单调帧龄>250 ms也拦截。
- 本轮数值、映射、MSPv2和历史回归、ARM构建、板端TERM/STOP恢复和640预览恢复通过；证据`artifacts/onboard-adaptation-20261113/`。当前约70 FPS/约68 Hz策略RC，仍FAILSAFE/未ARM/内参缺失，0.66V/0S被拒绝。`tools/deploy_onboard.py`只在台架更新并备份回滚。`tools/calibrate_camera.py`已实现棋盘采集/求解，但无真实棋盘图、未部署标定。不得称本次完成飞行适配或将73.93%称真机成功率。

- Luckfox Pico Mini RV1103，ARMv7/uClibc，约33.6 MB RAM；板端路径 `/oem/drone`。
- 用户2026-11-12报告实机起飞总重109 g、轴距90 mm、含桨扫掠范围最大边长110 mm、飞控居中、相机pitch 12°、1S 550 mAh；2026-11-13最新确认相机已改为上仰14°。当前`onboard/obs.c`及s44训练/历史配置仍按12°，14°观测适配与评估未完成，不能将棋盘内参加载当成安装角适配。独立仿真配置`cfg/hardware-109g.json`保存历史已知值，外廓用110 mm保守方形包围盒；桨径、厚度及最大推力仍未测，不能把旧默认值称实测。机载转换与时序权重已接入但未实飞。操作步骤、ANGLE手飞黑匣子与硬件仿真记录统一见`docs/hardware-calibration.md`。
- iNAV 10.0.0 / MSP API 2.6 / BFG4；UART `/dev/ttyS4`，115200 8N1。
- 用户2026-11-13确认两段手飞已接MTF02光流＋激光测距，但数据准确性未保证。navVel可作为未独立标定的导航估计记录，不能当硬件最大速度真值；证据见`artifacts/flight-speed-audit-20261113/`。
- 相机SC3336默认`/dev/video0`，640×480 CIF RAW10、stride1024、三个mmap缓冲，NEON转NV12后识别；启动前停rkipc（最多等待15秒）、复位缓冲并选640模式，再设置VBLANK34。`camera_mode=nv12`可回退ISP路径。
- SC3336高速驱动与RAW10识别已部署。高速模式内参未标定（camera_calibrated=0），不得使用旧模式内参放开策略输出；按模式与尺寸读取`/oem/drone/camera_intrinsics_raw10_640x480`，不自动读取旧的无尺寸文件。模块哈希、测试及回退见`docs/camera-120fps.md`；禁止在线卸载重载（曾触发CIF Oops）。
- 目标宽135 mm、高125 mm；左右灯条各56 mm、竖直居中。轮廓随roll旋转；灯条推算的外框保持 `quad_ok=0`。
- AUX4 1800≤PWM<2100 接管并退出ANGLE；900≤PWM<1800为ANGLE。AUX2旧接管绑定已移除，ARM及其他配置保留；Override掩码15仅覆盖四个主通道。
- 已验证：EEPROM重启保存、RV1103开机自启、异常退出/卡死恢复、预览暂停/退出恢复。
- 当前默认640×480／约70 FPS，策略推理与RC发送/确认约69 Hz（请求均70 Hz）；串口按时间调度，不在每个相机帧内阻塞等待或突发发送。iNAV串口任务约100 Hz、每次处理一条MSP命令，RC与遥测共享预算；115200带宽足够。训练历史按33.3 ms物理间隔取样。预览默认每4帧发送一次，理论约17.5 FPS。常驻采集时不要额外打开`/dev/video0`做v4l2格式查询，本轮曾伴随该操作出现CIF缓冲告警，服务重启后恢复；从状态文件读取camera_width/height。
- 目标连续5帧有效（RAW模式另需连续160 ms）、姿态/gyro≤250 ms、模式≤750 ms、Override开启、无FAILSAFE及ANGLE/HORIZON冲突，且RAW模式提供当前模式内参，才允许策略输出。
- 保护输出为中立方向和最低油门，不是悬停/降落。没有发送ARM命令。遥控器切换实测按用户要求跳过。
- 飞行缺口集中在 `onboard/README.md` 与 `docs/hardware-calibration.md`，不能把台架成功称为飞行验证。

## 训练契约

- 当前硬件相机同步仿真显式使用`cfg/hardware-109g-raw640-70fps.json`：640×480／70 Hz、dt=1/70、horizon840（12秒），140×140 mm穿框、109 g及110 mm保守外廓。`observation_period_s=1/30`保留机载物理历史间隔，执行器队列保留47–63 ms延迟。旧cfg不可覆盖，以免破坏历史复现和dataset恢复。工具`tools.eval_camera_cadence`复测冻结模型；`tools.test_camera_cadence`逐项核对70 Hz观测和时序历史与C实现。
- 640/70复测：TEST98765/98766/98767、每种子n2048、fresh/full840，先前选定temporal s44在日志推力补偿下4542/6144成功（73.93%±1.03个百分点测试种子样本标准差），s43为72.28%，MLP s25为44.50%；当前板端旧权重＋线性RC为0/6144。s44关闭补偿在TEST98765仅3/2048。结果`artifacts/camera640-70fps-sim-20261113/report.md`，本轮未训练或部署，不能将候选分数当板端成功率。

- 2026-11-13用户最新纠正为穿过门框任务，并确认实际净开口140×140 mm。135×125 mm曾确认为实心识别板尺寸，不是本次开口。穿框成功必须计入机体/桨盘碰撞余量，中心误差≤20 mm不能替代该判据。`impact`配置和结果不属于当前穿框结论。
- 域随机化审计：`tools/audit_gap_domains.py`核验真实reset采样、观测契约与已知建模缺口，`--strict`在配置不匹配或门洞未确认时非零退出；不是训练入口的自动拦截，也不是实机验收。最新结论统一见`docs/research-notes.md`，证据`artifacts/gap-domain-audit-20261113/`。
- 任务：70 mm轴距、40 mm桨四旋翼穿过140×140 mm门，速度范围1–4 m/s；实心黑板只用于台架识别。
- 主路线 BC→DAgger，2×192 tanh MLP，42维输入；BPTT保留作诊断。
- 观测必须偏航无关，不使用全局位置或磁航向。`o_b`由单位相机射线转机体系后乘距离，不能简化为`uv*range`。
- 仿真中的推力效率 `k_hat` 与部署端固定为1有区别，不能混称已实现在线估计。
- 留出评估：TEST_SEED=98765、fresh start (`informed_p=0`)、完整horizon、显式cfg。3种子n=2048结果0.973±0.002，来源 `runs/eval_rec192.txt`；这是仿真结果。
- 2026-11-12硬件迁移评估：三个既有模型在`tuned.json`重现97.28%均值，`hardware-109g.json`均0/2048成功，仅改质量也为0。当前`onboard/policy.h`全部8组权重/归一化数组精确匹配`runs/rec192_s1_r7.pt`。结果见`artifacts/hardware-sim-20261112/results.json`；不能把旧97%用于109 g实机。135×125 mm是实心识别板，不是已测门洞。
- 2026-11-12新增两阶段109 g训练候选：`runs/hw109_20261112_s0/best.pt`在`hardware-109g.json`留出成功率94.73%，但将输入限制成当前机载特征后仅7.28%；`runs/hw109_features_20261112_s11/best.pt`使用`cfg/hardware-109g-features.json`，观测11–14/41固定0，留出60.99%（另两个测试种子63.48%、62.74%）。两者均按SEL_SEED1234选中round11，TEST_SEED98765、n2048、fresh start、完整360步。不是三独立训练种子。候选C权重/数值回归在各自`candidate/`，板端尚未替换；不能把94.73%称为当前机载可用成功率。报告`artifacts/hw109-training-20261112/report.md`。
- 恢复DAgger必须用`--resume`保留dataset，不能用`--init`冒充续训。模型41维与42维不兼容。
- 2026-11-13日志对象独立配置`cfg/hardware-109g-log-thrust.json`：沿用受限特征，第一段RC油门局部拟合做电压补偿逆映射，两段联合拟合做对象；网络动作仍为牛顿。支持RC1588–1776 μs、3.04–3.41 V，其余为未测线性延拓，3.5 V的2.8 N端点仍是假设。第二段覆盖区内IMU代理RMSE0.06595 N；不是推力台精度，联合对象没有独立验证。三组迁移训练种子23/24/25从同一109 g受限候选初始化，全部标签重新采集；每组保留dataset恢复到round12。结果`artifacts/log-thrust-training-20261113/report.md`，候选位于各`runs/hw109_logthrust_20261113_s*/candidate/`。候选需`thrust_map.h`电压补偿及裁剪后牛顿动作历史，不能只换权重；板端尚未接入。
- 上述日志对象TEST98765/n2048/fresh/full360：同条件旧109 g受限候选59.62%，新种子23/24/25分别65.23/64.55/65.92%，均值65.23%±0.68个百分点（样本标准差）。仅按SEL1234选中seed25/round12，相对旧候选+6.30个百分点；终止前80.07%命令在局部RC覆盖。关闭补偿、沿用线性RC时旧109 g与新选中候选均0/2048。候选C策略/转换数值检查通过，非实飞结论。禁用新模型可精确复现原配置旧1249/2048。

## 修改与验证

- 保留无关工作树修改，不自动提交或恢复用户删除。
- 禁止新增`.bak_*`代码副本；用Git记录修改。临时文件用系统临时目录，编译产物进`onboard/build/`。
- 机载修改后运行`make -C onboard all test`；涉及视觉几何时再运行`python3 tools/test_rotated_geometry.py`。
- `sim/`或`train/`行为变更后清项目`__pycache__`，运行`.venv/bin/python -m tools.costcheck`及`-m tools.costorder`，确认成功/碰撞/超时代价排序。
- 性能断言须注明cfg、种子、horizon、reset协议和测试种子。小于10个百分点的提升用多种子验证。
- Linux源码保持LF；可执行shell脚本755，源码、权重与文档644。多行操作先保存脚本，避免PowerShell/WSL嵌套转义。
