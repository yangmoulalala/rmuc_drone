# 训练与评估

当前训练路线为 BC → DAgger，宽192；42维原始观测经时序编码为142维策略输入。`train/bptt.py`用于诊断和对照；根目录原有的`run_train.*`、`run_validate.sh`为旧BPTT配方，已经退役。

## 环境

在项目根目录使用`.venv/bin/python`，后台任务使用tmux。历史实验显式指定`cfg/tuned.json`，当前硬件实验使用`cfg/hardware-current.json`。一般`Params()`仍为研究/历史默认值，不能代替显式活动配置。

```sh
.venv/bin/python -c 'import torch; print(torch.__version__, torch.cuda.is_available())'
```

预览另需Paramiko、NumPy、Pillow；不需要在RV1103上安装Python。

### 当前110 g／14°、RAW640／70 FPS仿真

当前硬件配置为`cfg/hardware-current.json`：110 g、14°上仰、光心前25/上20 mm、RAW640内参/畸变、45 mm桨、65 mm厚度、110 mm保守方形外廓及140×140 mm净开口。灯条契约保持法向/quad及推力效率输入关闭，首次不可见目标不使用几何真值初始化。物理可见范围按标定K/D投影；策略uv维持虚拟视场约定；距离使用56 mm灯条长度代理，识别板135×125 mm和碰撞门洞140×140 mm分开；检测噪声仍为近似模型。

`task.observation_period_s=1/30`保持机载`onboard/obs.c`的训练物理历史间隔：图像差分和滤波状态按33.3 ms前插值，四条动作按对应过去时刻因果保持，丢检年龄按秒累计。时序模型的2/4/8/16/32训练周期历史也按物理时间选样，不按70 Hz帧计数。执行器命令队列支持跨多个周期的完整47–63 ms延迟，不因提频而裁短。旧实验配置保持原值，以便复现和恢复原dataset。

```sh
.venv/bin/python -m tools.test_camera_cadence
.venv/bin/python -m tools.audit_gap_domains \
  --cfg cfg/hardware-current.json \
  --out artifacts/hw110-14deg-lamp56-20261115/domain-audit.json --measured-gate-mm 140 140 --strict
.venv/bin/python -m tools.eval_hardware \
  --cfg cfg/hardware-current.json \
  --checkpoints runs/hw110_14deg_lamp56_20261115_s55/best.pt \
                runs/hw110_14deg_20261114_s54/best.pt \
                runs/hw109_temporal_20261113_s44/best.pt \
  --n 2048 --seeds 98765 98766 98767 --bands none \
  --out artifacts/hw110-14deg-lamp56-20261115
```

当前正式评估在固定测试种子98765/98766/98767、各2048回合、fresh start、完整840步/12秒下进行。按SEL1234/n512选出的s55/round5成功2530/6144（41.18%，测试种子样本标准差0.88个百分点）；冻结s54同条件2203/6144（35.86%），冻结s44同条件2455/6144（39.96%）。s55以s54初始化、在修正后的识别板/灯条几何上重新采集DAgger标签，round0+8轮、训练种子55。测试种子不是独立训练复现；碰撞仍占主要失败，不代表实飞通过。报告在`artifacts/hw110-14deg-lamp56-20261115/results.json`。第一版s54的41.00%属于旧面积测距条件。

当前DAgger入口默认使用`hardware-current.json`和s44初始化。新任务每个配置从头采标签，不沿用12°dataset。`temporal_dagger.collect`按控制周期设置物理历史采样；恢复只能使用同一新目录、配置和种子配合`--resume`。

```sh
.venv/bin/python -m train.temporal_dagger \
  --cfg cfg/hardware-current.json \
  --init runs/hw110_14deg_20261114_s54/best.pt \
  --out runs/hw110_14deg_lamp56_20261115_s55 \
  --seed 55 --rounds 8 --iters 2000 --envs 256
```

### 接近轨迹教师与近门训练

`--teacher-heading ray`把特权教师的参考轴改为起步时指向目标的水平射线，沿同一方向接近，减少依赖学生未观测到的门法向的转向标签。教师的平移和推力标签仍使用仿真真值，不能直接部署。该选项只改变标签，实际门姿态、140 mm开口、110 mm碰撞外廓、感知噪声、随机化和评估协议均保持活动配置。默认`gate`保留原教师。

`--near-weight`、`--near-d`、`--lr`和`--max-data`可显式控制原有训练参数。`--renormalize`只用新任务初始训练数据估计固定均值/尺度，并等价调整首层权重与偏置，保持初始化策略函数；不使用选模或测试数据。不同教师必须新建任务重新采标签，不能复用旧dataset。恢复时必须保留保存的教师和训练参数，工具会拒绝不匹配的配方。

```sh
.venv/bin/python -m train.temporal_dagger \
  --cfg cfg/hardware-current.json \
  --init runs/hw110_14deg_lamp56_20261115_s55/best.pt \
  --out runs/new_ray_s56 --seed 56 --rounds 8 --iters 2000 --envs 256 \
  --teacher-heading ray --near-weight 8 --renormalize
# 恢复同一任务时补 --resume，并保留同一 cfg、seed 和上述配方选项。
.venv/bin/python -m tools.test_approach_teacher
```

2026-11-15按此配方训练种子56/57，分别只按SEL1234/n512选中round7/8，测试前冻结主候选seed56/round7。同一活动配置、测试种子98765/98766/98767各2048回合、fresh start、完整840步下，原s55为41.18%，新s56为47.25%（+6.07个百分点），新s57为45.54%。候选已导出至`runs/hw110_14deg_ray_20261115_s56/candidate`并通过C/ARM检查，身份在`cfg/next-policy.json`；未安装板端。完整结果及负实验见[研究结论](research-notes.md#110-g14本地策略提升2026-11-15)和[报告](../artifacts/policy-improvement-20261115/held-out/report.md)。

交互网页入口`runs/report.html`：`.venv/bin/python -m tools.build_report`从保存的`results.json`和`domain-audit.json`生成，展示每个测试种子的模型对照、碰撞/超时统计、当前几何、域审计限制及完整JSON下载，无外部资源依赖，不重新运行模拟。以项目根目录启动HTTP服务即可打开`http://127.0.0.1:8877/runs/report.html`。旧60 g页面可用`--legacy --out runs/report-legacy-20261111.html`独立生成，页面入口明确标为历史条件，旧轨迹不作为本轮证据。

## 训练与恢复

```sh
bash tools/launch.sh rec192 0 "--hidden 192" \
  "--hidden 192 --rounds 20 --envs 1024 --iters 3000 --max-data 8000000 --near-weight 4 --band-mult 3 1 1 1"
```

日志为`runs/dg_rec192_s0.log`，BC输出`runs/bc_rec192_s0`，DAgger输出`runs/dg_rec192_s0`。中断后重新运行同一命令；检测到`dataset.pt`时会使用`--resume`保留聚合数据。

独立入口为`train/bc.py`、`train/dagger.py`；用各自`--help`查看参数。`--init`表示新任务的初始化，不能替代`--resume`续训。不要加载41维旧checkpoint到42维网络。

### 109 g硬件迁移

两份配置采用109 g质量、90 mm轴距、110 mm保守方形碰撞包围盒、12°相机上仰和原140×140 mm门洞：

- `cfg/hardware-109g.json`：保留历史仿真特征，用于区分物理参数适配本身的效果。
- `cfg/hardware-109g-features.json`：`cam.quad_features=false`、`task.thrust_feature=false`，观测11–14和41固定为0，匹配当前机载没有测量门法向、`quad_ok=0`、`k_hat=1`的特征可用性。42维维数与牛顿/角速度动作契约不变。专家仍可使用仿真真值和内部推力估计提供特权标签；这些信息不传给学生。

这两个开关只控制观测，不改变物理动力学或伪装成已经标定的RAW检测器。视场、检测噪声和实际推力到RC的转换仍需单独实测。135×125 mm是实心识别板，不是本次穿越门洞。

2026-11-12先从原机载模型初始化新物理任务，再从物理适配模型初始化特征受限任务。每个新任务重新采集专家和学生数据，**不复用60 g任务的标签**。命令如下，已有输出目录请先按恢复说明处理，不能覆盖dataset：

```sh
.venv/bin/python -m train.dagger --cfg cfg/hardware-109g.json \
  --init runs/rec192_s1_r7.pt --out runs/hw109_20261112_s0 \
  --hidden 192 --seed 0 --rounds 12 --envs 1024 --iters 3000 \
  --max-data 8000000 --near-weight 4 --band-mult 3 1 1 1

.venv/bin/python -m train.dagger --cfg cfg/hardware-109g-features.json \
  --init runs/hw109_20261112_s0/best.pt --out runs/hw109_features_20261112_s11 \
  --hidden 192 --seed 11 --rounds 12 --envs 1024 --iters 3000 \
  --max-data 8000000 --near-weight 4 --band-mult 3 1 1 1
```

`rounds=12`表示BC第0轮后再做12轮DAgger；选模始终用seed1234、n512、fresh start和完整360步。`best.pt`按选模成功率选择，`round-NNN.pt`保留每轮模型；`dataset.pt`保存聚合标签，`metrics.jsonl`记录验证曲线，`training-manifest.json`记录初始化权重哈希、源码哈希、参数和设备，checkpoint也记录有效配置。新版本专家数据集排除已终止episode的后续积分状态。

恢复同一任务使用`--resume`和相同配置、宽度及种子；新格式dataset会拒绝会改变标签语义的配置变化。旧默认值的兼容字段允许补齐。不要用`--init`冒充续训，或在恢复时修改原配置文件。

训练后使用`tools.eval_hardware`评估单文件checkpoint，再使用`tools.export_candidate`导出独立候选包并验证实际C前向：

```sh
.venv/bin/python -m tools.eval_hardware --cfg cfg/hardware-109g-features.json \
  --checkpoints runs/hw109_features_20261112_s11/best.pt --n 2048 \
  --out artifacts/hw109-feature-evaluation

.venv/bin/python -m tools.export_candidate \
  --checkpoint runs/hw109_features_20261112_s11/best.pt \
  --dataset runs/hw109_features_20261112_s11/dataset.pt \
  --out artifacts/hw109-candidate
```

导出目录必须是新目录。工具生成`policy.pt`、`policy.h`、`golden.txt`、配置及清单，用现有`onboard/policy_runtime.c`与`policy_test.c`验证256组新数据；预先包含候选头文件，避免误测旧权重。导出不替换当前机载文件，也不连接板端。最终成绩及候选位置统一记录于[硬件标定说明](hardware-calibration.md)。

## 留出评估

2026-11-13日志推力适配使用独立`cfg/hardware-109g-log-thrust.json`，从109 g特征受限候选初始化，重新生成新执行器下的全部标签。`--init-student-data`使第0轮拟合前也采集初始化策略在新对象上的状态，不读取旧dataset；仍需用`--resume`恢复同一任务。日志和权重在`runs/hw109_logthrust_20261113_s{23,24,25}/`，结论及完整实际命令见`artifacts/log-thrust-training-20261113/report.md`和各任务`training-manifest.json`。这些是相同预训练权重出发、独立数据/训练随机种子的迁移复现，不是从随机权重独立训练。

局部曲线可用`.venv/bin/python -m tools.fit_thrust --out artifacts/new-local-fit`重算；原始日志路径默认`artifacts/blackbox-flight-20261112/`。新配置内嵌系数和拟合文件哈希，训练不依赖运行时加载拟合文件。模型适配后继续使用TEST_SEED98765、n2048、fresh start和完整360步，不能将旧对象上的60.99%直接当作相同条件的对照。导出工具会额外生成`thrust_map.h`、转换说明和4096点C/Python数值检查；它们尚未接入机载。

```sh
.venv/bin/python tools/eval_seeds.py runs/dg_rec192_s0 \
  --which best --cfg cfg/tuned.json --n 2048
```

该命令在前述训练完成后使用；`eval_seeds.py`接收训练目录而不是单个`.pt`文件，可传入多个目录比较种子。评估使用TEST_SEED=98765、fresh start、完整horizon；选模使用SEL_SEED=1234。已保存的结果见`runs/eval_rec192.txt`：三种子总成功率0.973±0.002。这是仿真结果，不能推算真机成功率。

## 多尺度历史候选（2026-11-13）

实验入口`train/temporal_dagger.py`在现有42维观测上增加t−2/4/8/16/32个30 Hz周期的20项历史，网络输入为142维，保留两层192 tanh。第二版历史包含长宽比；当前机载灯条流程把该量固定为1，因此原1280像素仿真成绩仍不能当作320×240实机成绩。正式比较仍显式使用`cfg/hardware-109g-log-thrust.json`，没有缩短任务距离、放大门洞或更改110 mm方形外廓。

```sh
.venv/bin/python -m train.temporal_dagger \
  --cfg cfg/hardware-109g-log-thrust.json \
  --init runs/hw109_logthrust_20261113_s25/best.pt \
  --out runs/new_temporal_s43 --seed 43 --rounds 12 --iters 3000

# 同一任务保留聚合数据恢复；种子和有效配置必须相同
.venv/bin/python -m train.temporal_dagger \
  --cfg cfg/hardware-109g-log-thrust.json \
  --out runs/new_temporal_s43 --seed 43 --resume --rounds 4

.venv/bin/python -m tools.eval_hardware \
  --cfg cfg/hardware-109g-log-thrust.json \
  --checkpoints runs/new_temporal_s43/best.pt --n 2048 \
  --out artifacts/new-temporal-test
```

每个episode显式重置历史；训练不保存终止后的状态。恢复读取`dataset.pt`、`last.pt`及checkpoint内的历史索引，不能用`--init`代替。恢复首轮沿用已保存数据，优化器重新创建，不保证与不中断训练逐位相同。`best.pt`始终按SEL1234/n512选择；冻结后测试98765/98766/98767，各n2048、fresh start、完整360步。不同评估种子不是不同训练种子。

`tools.export_candidate`支持导出142维候选及其专用`temporal_obs.c/h`。C适配器使用单调时间戳按物理30 Hz采样历史，不能按相机帧计数。2026-11-13机载已接入s44/round12、历史编码及电压推力转换；旧42维权重会因维数不匹配被拒绝。导出本身仍不更新板端，台架部署与回滚使用`tools/deploy_onboard.py`，不会解除输出保护。候选C前向、历史与ARM检查：

```sh
.venv/bin/python -m tools.test_temporal_policy
.venv/bin/python -m tools.test_temporal_runtime --candidate runs/new_temporal_s43/candidate
```

独立实验配置`hardware-109g-imu-adapt.json`只用于因果IMU推力估计研究，默认历史估计路径保持不变；`hardware-109g-raw320-sensitivity.json`用于分辨率、固定长宽比和首次不可见目标初始化的敏感性分析，不是已标定的实机数字孪生。研究结果、负结果及正式候选见`artifacts/policy-research-20261113/report.md`。

## 可视化与诊断

### 域随机化审计

当前穿框任务实际净开口已由用户确认为140×140 mm；不要沿用实心识别板尺寸，或用`impact`结果声称穿框成功。已存在的随机化和未覆盖项统一记录于[研究结论](research-notes.md#当前穿框任务与域随机化审计2026-11-13)。以下独立审计不启动训练、不连接板端：

```sh
.venv/bin/python -m tools.audit_gap_domains \
  --cfg cfg/hardware-109g-raw640-70fps.json \
  --out artifacts/new-gap-domain-audit.json --measured-gate-mm 140 140 --strict

.venv/bin/python -m tools.test_gap_domain_audit
```

不提供尺寸时`--strict`预期返回1；`--measured-gate-mm WIDTH HEIGHT`输入净宽/净高毫米值，审计会核对配置，不能靠输入未经测量的仿真尺寸消除错误。该选项只核验，不修改配置。即使没有error，仍须逐项阅读warning；独立噪声不能代表真实检测器，审计通过不等于90%实机成功率。

```sh
.venv/bin/python tools/collect_viz.py --ckpt runs/h192near_r22.pt --cfg cfg/tuned.json
.venv/bin/python tools/build_report.py
# 输出 runs/report.html

.venv/bin/python -m tools.replay --n 24
.venv/bin/python -m tools.check_replay --data runs/replay.json
.venv/bin/python -m tools.build_replay
# 输出 runs/replay.html

.venv/bin/python -m tools.costcheck
.venv/bin/python -m tools.costorder
```

`runs/`保留了跨代码版本的历史实验，旧日志不能直接与当前配置比较。关键模型与结果未在结构清理中移动或删除。

回放默认从`cfg/current-policy.json`读取冻结时序候选，当前为s55/round5及`cfg/hardware-current.json`。seed98765、n24、fresh start、完整840步，全部样本按原顺序保留；当前10次成功、14次碰撞，共8722帧。它是独立小批次，不能替代6144回合的41.18%正式成绩。页面从哈希匹配的正式评估读取统计，并明确显示两种样本量。1×按70 Hz播放，支持进度拖动、逐帧、跳到过门、五种视角和深链接。

回放将位置与姿态统一到门坐标系，绿色碰撞投影由110 mm方形包围盒8顶点的精确凸包生成，不能沿用旧四桨盘模型。相机为640×480几何感知示意，非视频；策略法向/quad保持屏蔽，可选几何真值叠加不输入策略。终止步增加门平面插值姿态，避免动画在过门前结束；该帧不伪造新相机观测。`check_replay`核对规范评估的结局计数、成功余量、每帧外廓投影、特征屏蔽与时间戳，结果保存`runs/replay.validation.json`。历史60 g自包含页面保留在`runs/replay-legacy-20261111.html`。
