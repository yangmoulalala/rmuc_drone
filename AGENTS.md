# 项目协作约定

更新：2026-11-18。先读[README.md](README.md)，再读对应策略README及[当前机载说明](onboard/README.md)。旧的追加式项目账本完整保存在`/home/yang/drone-cleanup-archive-20261117-0600/before-edit/AGENTS.md`。

## 三种方案与记录

- 主分支时序DAgger：`strategies/temporal_dagger/`，s55/round5；这是当前已部署模型。
- 非对称PPO：`strategies/asymmetric_ppo/`，按SEL1234/n512选seed61/iter50；不能因测试seed62略高改选。
- 视觉惯性控制：`strategies/visual_inertial/`，固定27假设、1.25 m/s、2 m启用、至少20帧，网络回退s56/round7。
- 每种方案在`best/`只留一套被选中记录。PPO和视觉惯性使用s56作为初始化/回退，不代表替换主分支的s55。新训练/报告进`work/`，禁止覆盖现有`best/`。
- PPO按测试种子98765/98766/98767得47.23%，与s56的47.25%无实质差异。视觉惯性六种子得90.93%，依赖仿真合成导航速度/比力。onboard的MTF02 MSPv2/水平保持运行时已于2026-11-17部署到RV1103并在保护态运行；UART3已启用，光流与测距各约49 Hz，通信验证通过，未完成传感器比例/轴向标定或飞行验证。三者的仿真指标都不是飞行通过。
- `onboard/policy.h`是板端C推理权重，checkpoint和导出基准唯一保存在时序DAgger的`best/`。两处不构成两套训练记录。
- 当前分支`codex/visual-inertial-control`已包含PPO研究分支历史；`main`仍有s55主方案历史。分支与现有未提交飞控修改不重置、不自动提交。用户的`inav g4/`固件树没有独立.git，父仓哈希不等同固件原版本。

## 当前硬件与安全边界

活动配置`cfg/hardware-current.json`：110 g、90 mm轴距、45 mm桨、65 mm机身厚度、110 mm保守碰撞方盒；RAW640相机上仰14°，光心前25/左0/上20 mm。净开口140×140 mm，识别板135×125 mm，测距灯条56 mm，分开建模。旧109 g/12°模型不用于当前结果。

策略uv为右正/上正；机体系FLU前/左/上。去畸变光线经14°旋转后乘距离，光心平移只进投影一次。2026-11-16已确认Viewer旋转0下RAW正向，`CAMERA_SENSOR_ROLL_DEG=0`；Viewer显示旋转独立，禁止重新加入180°策略取反。

42维传感器观测经因果多尺度历史编码为142维，网络2×192 tanh；真实门法向/quad和推力效率对学生屏蔽。控制目标70 Hz，物理历史间隔1/30 s；最大推力2.8 N、47–63 ms延迟等保留估计性质。

2026-11-17机载100 Hz反馈/70 Hz策略与RC运行时已部署；板端状态确认MSPv2 0x2F30协议v2正常、快照连续、armed=0、Override关闭，当前仍由FAILSAFE保护。32个gyro历史对齐，BFG4串口任务250 Hz低优先级；1.2 rad/s、600 ms渐入、RAW/20°预测、500 ms回正及超时锁定保留。MTF02默认`/dev/ttyS3`已启用（MMIO `0xFF4D0000`），接收MSPv2 `0x1F01/0x1F02`；一次只读导入飞控参数得到比例4、轴向CW90(enum2)，已固化到`onboard/mtf02.h`，运行时不再读取飞控参数。台架读数20 mm、flow quality约67，低于定点门槛。独立UART线程估计接收间隔。已实现无目标自动进入位置/测距高度/航向保持，100 ms无目标且300 ms传感器稳定后进入，健康定点下目标稳定恢复自动回视觉；保留ARM/接管/FAILSAFE等门禁。测距定高限±2 m/s²，传感器失效退出并锁存；软件闭环测试通过，未做ARM或飞行。原候选报告在`artifacts/feedback-100hz-control-70hz-20261117/report.md`。

Luckfox Pico Mini RV1103/ARMv7 uClibc，板端`/oem/drone`；iNAV10/MSP2.6/BFG4，ttyS4/115200。原RAW采集640×480约70 FPS；并行Viewer每8帧传320×240。当前候选测试不等于新固件或飞行验收。

用户接受11月14日bench模型、11月16日退出行为，且授权RAW640模型供s55策略使用；不重复询问。批准绑定模式/尺寸、模型SHA和策略ID；缺失/不匹配继续保护，不篡改标志。用户报告拆桨轴向、AUX4/失联和退出检查通过；空中接管无新增验收。AUX4 1800–2100高档接管并退出ANGLE，900–1800为ANGLE；输出保护为中立方向和最低油门，不是悬停/降落。电池/模式/ARM/FAILSAFE/相机授权/时效检查均保留。

不要在线卸载相机驱动；运行策略时不要并行访问`/dev/video0`查询格式。当前持久日志仅存遥测，不存图像，断电尾部可能丢失。不能用重启后未ARM、无目标记录解释更早飞行失败。

## 改动与验证

2026-11-18已完成v3/v4实飞日志取证（`work/hold-v3-flight-diagnosis-20261118/`、`work/hold-v4-flight-diagnosis-20261118/`）并部署定点控制器v5（`position_hold_version=5`，`drone_shadow` SHA256 `1d7627c4a4089efd9bf23b0e87bed9328fd764475e0d284034aab4a7f9e5c0c0`，回滚`/root/drone-camera-releases/current-policy-20261118-174217/rollback.sh`，记录`work/hold-v5-deployment-20261118/`）：
- **纯ToF抗振运动学定高已在v4实飞验证通过**：v4试飞（`boot 8624ef42`，连续5.90秒接管）在电池压降深至`3.14 V`、`MSP_RAW_IMU`出现`-6.99 m/s²`强振整流条件下，离地高度全程稳定在`0.854..1.037 m`（围绕`0.965 m`目标波动`±9 cm`），航向保持在`56.4°..58.2°`，彻底消除了v3的冲顶与掉高。
- **定位并修复v4单向平漂根因（根除`drone_shadow.c`同帧双重调用`flight_safety_apply` + 新增水平配平积分）**：v4日志表明光流（`CW270_DEG_FLIP=8`）与`position_hold_step`已准确测出东南向漂移并给出`-8.5°`左倾制动目标（期望`RC=1391`），但`drone_shadow.c`的等待期自稳分支（`visual_wait_leveling`）未排除`hold_request==1`，在`position_hold`之前先调用了一次`FLIGHT_SAFETY_LEVEL_RECOVERY`，导致同帧第二次调用`FLIGHT_SAFETY_POSITION_HOLD`时`dt=0 ms`、角加速度限幅将水平输出100%钳位成`0°`水平自稳（实际`sent_rc≈1496`），使飞机带着入场初速度匀速平飘。v5将安全层调用改为严格互斥单次执行，并在`position_hold.c`加入带饱和抗积分风up的有界水平配平积分器（`Kp=1.3, Kv=2.4, Ki=0.25`，限幅`±0.60 m/s²`≈`±3.5°`）以抵消电池重心偏移与安装零偏。
- **接管过渡与持久诊断保留**：`HoldPrefilter`平衡态学习`[-1.5, +2.5] m/s²`双极性悬停偏置（上锁清零）；持久日志单文件384 KiB（断电重启后`boot 8624ef42`完整保留）。注意：v5仍需新一轮实飞确认三轴定点稳态效果。

历史v2诊断保留于`work/hold-v2-flight-diagnosis-20261117/report.md`（七次接管中六次因`range_jump`进入永久渐降）。

- Linux源码LF；shell 755，代码/权重/文档644。构建只进`onboard/build/`，新数据/网页进忽略目录`work/`。
- 机载变更执行`make -C onboard all test`；视觉几何再执行`python3 tools/test_rotated_geometry.py`。
- sim/train行为改动清`__pycache__`，执行`.venv/bin/python -m tools.costcheck`和`-m tools.costorder`。
- 策略回归执行三个策略目录各自test及共享时序/几何测试。回放用`tools.check_replay`做完整时域独立核验。
- 性能记录cfg、训练/测试种子、n、fresh-start协议和horizon。不得按测试集选模型；多测试种子不等于独立训练复现，小于10个百分点提升需多种子验证。
- 部署/刷机/ARM等外部动作按用户授权和`tools/deploy_onboard.py`的门禁处理；本次项目清理不得连接或修改板端状态。
