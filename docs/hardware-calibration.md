# 硬件标定操作手册

更新：2026-11-13。适用设备：Luckfox Pico Mini RV1103、SC3336、iNAV 10.0.0、1S电池，当前相机模式为640×480 RAW10／约70 FPS。按下面顺序操作；所有命令均在 **WSL Ubuntu终端** 执行。检测器保持不变。

**当前运行参数已同步为110 g、RAW640和相机上仰14°。** `cfg/hardware-current.json`记录实测偏移、桨径、厚度及bench内参/畸变；`onboard/obs.c`按14°转换射线。识别板135×125 mm、灯条56 mm、净开口140×140 mm分开建模；s55/round5已重新采集标签训练并受保护部署，三测试种子成绩41.18%（2530/6144），仍主要因碰撞失败，不是飞行批准。第4步模型安装和台架验证已完成；相机模型仍为bench。棋盘内参不包含安装pitch，飞控`align_board_pitch=-5`是另一项补偿，**不要改成14来代替相机角度**。

## 1. 准备工具、建立本次记录

准备：电子秤、直尺/卡尺、量角工具或数显倾角仪、万用表、平整硬质棋盘板、遥控器、iNAV Configurator。测推力还需要专用固定架和带记录能力的推力台；没有推力台可先完成其余项目。

台架步骤拆下全部螺旋桨，ARM关闭，AUX4保持低/中档（ANGLE）；接电池前先完成这一检查。手飞采样到第8节再装桨。相机和UART均只允许一个程序占用，使用Configurator前停止预览和策略服务。

```sh
cd /home/yang/drone
.venv/bin/python -m pip install -r tools/requirements-calibration.txt
python3 -c 'import paramiko, numpy, PIL; print("预览依赖正常")'

# 在此终端保留CAL_DIR变量；已有照片或结果时，重拍须换一个新目录
CAL_DIR="artifacts/hardware-calibration"
mkdir -p "$CAL_DIR"
printf '%s\n' "$CAL_DIR"
python3 tools/board_ssh.py /oem/drone/status_policy.sh > "$CAL_DIR/status-before.txt"
cat "$CAL_DIR/status-before.txt"
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
```

板端默认地址`172.32.0.93`、用户`root`；后续`scp`提示密码时输入当前板端密码（初始为`luckfox`）。`board_ssh.py`也使用这个地址。若连接失败，先恢复WSL到板端网络连通。

检查状态中的`armed=0`、`override_active=0`、`pixel_format=raw10`、`camera_width=640`、`camera_height=480`。`camera_calibrated=0`说明尚未装入当前模式内参，符合目前状态。只接USB时出现`0.66 V/0S`和`battery_invalid`不能用于电池标定。

在本次目录创建记录表，之后把`待测`逐项填好：

```sh
cat > "$CAL_DIR/measurements.md" <<'EOF'
# 本次实机标定记录
- 日期、操作者：待填
- 飞控版本、profile、板端程序版本/哈希：待填
- 最终起飞质量（含电池、相机、RV1103和线材）：110 g（2026-11-14测量）
- 轴距：90 mm（此前测量）
- 桨型号、实际直径：45 mm三叶桨，螺距1.5 in（用户报告）
- 含桨最大长/宽、含电池厚度：最大边长110 mm，高度65 mm
- 相机pitch：约上仰14°；精密倾角误差未记录
- 相机roll/yaw偏差：约0°（用户报告）
- 相机光心相对机体中心的前/左/上偏移：25/约0/20 mm（用户测量）
- 电池型号/串数/容量：1S 550 mAh，实际型号待填
- 内参报告和所用图像目录：待填
- 万用表电压 / 飞控电压 / 板端电压：3.833/3.84/5 V（保留用户原始记录；5 V电源轨归属需以测点记录为准）
- 距离复核、轴向检查、AUX4/失联结果：用户报告正确；拆桨物理方向/模式/失联检查完成
- 原始黑匣子、日志头、动作时间说明、视频：复用既有记录（按用户指示）
- 推力台数据、端到端延迟结果：无推力台；2.8 N和47–63 ms仍为假设，不作为测量结果
EOF
```

## 2. 测尺寸和相机安装角

1. 按最终飞行状态装电池和附件称重，随后继续拆桨台架操作。量桨直径、扫掠外廓长宽和含电池厚度，填入记录表；不要用轴距推算桨直径。
2. 以机体定义的水平面作基准，用倾角仪测相机**光轴**上仰角，记录14°及测量误差。镜头外壳不一定平行光轴，单量外壳角度只能作初测；用远处同高度目标复核是否与预期光轴一致。
3. 量相机光心相对机体中心的三方向偏移，检查相机有没有左右歪斜。标定期间固定支架、镜头焦距和焦点。
4. 分清两个目标：**135×125 mm实心板、两条56 mm灯条用于台架识别；140×140 mm净开口门框用于最终穿越。** 不要拿实心板试穿。

完成标准：记录中有实测数值、测量基准及误差；2.8 N最大推力、20 mm厚度和相机前移20 mm等旧假设不算已测。现有110 mm保守方形外廓留在历史配置中，新测量后建立独立硬件配置，保留`cfg/tuned.json`及旧实验配置。

## 3. 拍棋盘，求当前RAW模式内参

### 3.1 做一块棋盘

下面按**9列×7行内角点**的棋盘，也就是10×8个方格，四周留白，贴在平整硬板上。按100%打印，关闭“适应纸张”。示例每格20 mm；用尺量实际格长，若不是20 mm，下面命令的`--square-mm`填实际值。`--columns`和`--rows`填实际内角点数（分别比方格列数、行数少1），灯条板不能代替棋盘。

### 3.2 打开预览并采集

另开WSL终端1运行：

```sh
cd /home/yang/drone
python3 tools/live_preview.py --port 8765 --every 4
```

Windows 浏览器打开终端打印的 `Preview (Windows / WSL)` 地址，WSL 内可用 <http://127.0.0.1:8765/>。保持终端1运行。在第1节设置过`CAL_DIR`的终端2先检查棋盘检测：

```sh
.venv/bin/python -m tools.calibrate_camera \
  --check-preview --columns 9 --rows 7 \
  --capture-url http://127.0.0.1:8765 --check-seconds 15 \
  --out "$CAL_DIR/preview-check-$(date +%Y%m%d-%H%M%S)"
```

执行后有15秒将完整棋盘摆到画面中间并停稳，检测成功立即显示`FOUND`并退出。`--check-preview`不求解内参，也不往采集目录存照片；输出的`preview-check.png`与浏览器方向一致，检测成功时叠加彩色角点。若只有`NOT FOUND`，先查看该图，恢复上一批可识别的距离，保持全部角点和白边可见、增加照明、确认9×7为内角点数；暂不做大倾斜或推近。识别成功后再开始正式采集。WSL中的采集程序可直接访问`127.0.0.1`，Windows浏览器继续使用WSL地址。

正式采集命令如下，URL以当前预览地址为准：

```sh
.venv/bin/python -m tools.calibrate_camera \
  --images "$CAL_DIR/images" --out "$CAL_DIR/result" \
  --mode raw10 --columns 9 --rows 7 --square-mm 20 \
  --capture-url http://172.26.73.224:8765 --capture-seconds 90
```

采集的90秒内，缓慢移动棋盘到图像中间、四角和边缘，改变远近、左右/上下倾斜；在不同位置停稳。棋盘全部角点保持可见且清晰，避免反光、运动模糊。目标是20–30个有明显变化的有效视图，终端会显示`Saved view ...`。每5次检测还会打印检查帧数、检测成功数、新保存数及当前提示；结果目录中的`capture-last.png`保存最近一次诊断图，`report.json`的`capture`字段保存采集计数。诊断图不参与标定。工具自动取未画框的`/raw.nv12`亮度图，**不要另存带检测框的`snapshot.jpg`来标定**。

### 3.3 看结果，失败时重拍

```sh
cat "$CAL_DIR/result/report.json"
ls "$CAL_DIR/result"
```

通过须同时满足：

| 检查 | 程序要求 |
|---|---|
| 输入 | 当前模式640×480，至少15个可用独立视图 |
| 位置变化 | 棋盘中心横向、纵向跨度分别至少为图像尺寸15% |
| 远近变化 | 棋盘图像宽度最大/最小至少1.4倍 |
| 拟合误差 | `training_rms_px ≤ 0.8` |
| 留出误差 | `held_out_p95_px ≤ 1.0`（每5张留1张） |
| 当前针孔模型能否使用 | `max_full_image_undistortion_px ≤ 1.0`，且内参范围合理 |
| 最终判定 | `runtime_pinhole_accepted: true`，进程退出码0 |

通过后才会生成`$CAL_DIR/result/camera_intrinsics_raw10_640x480`，内容是一行`fx fy cx cy`，单位为像素。失败时退出码2，并保存拒绝原因；部分采集/网络错误会直接终止，需要先处理报错。视图不足或模糊就重拍；畸变过大则需补充运行时观测去畸变适配，不能放宽阈值或手填猜测内参。

程序允许复用空的采集/结果目录，因此前一次失败只留下空目录时，可直接重跑原命令。如果采集中断且已有照片，在相同相机模式、棋盘和格长下，给原命令加 `--resume-capture` 即可保留照片、接着编号补采。结果目录仍须为空；若已有报告，给 `--out` 选一个新目录。重拍另一组数据时，采集和结果均使用新路径，程序默认拒绝覆盖。

只对已有图像重算时，可以这样运行（省略采集参数，棋盘参数须与原采集一致）：

```sh
.venv/bin/python -m tools.calibrate_camera \
  --images "$CAL_DIR/images" --out "$CAL_DIR/result-recheck" \
  --mode raw10 --columns 9 --rows 7 --square-mm 20
```

采集结束后在终端1按Ctrl+C退出。预览退出会恢复它启动前的服务状态；因为第1节已停服务，此时应仍为停止状态。

### 3.4 2026-11-14首次31张实拍后的处理

首批9×7内角点、20 mm格长图像已采集，原报告为训练RMS0.519 px、固定留出P95 1.099 px、全画面最大去畸变位移75.36 px，`runtime_pinhole_accepted=false`。原图和报告保留，尚未生成或安装可用的四参数内参。

诊断使用5折交错留出：无畸变针孔模型P95约2.484 px，简单k1/k2径向模型约0.990 px，默认五参数模型约0.985 px。五参数模型的分组边缘校正量为75–106 px，简单径向模型约55–57 px。这提示畸变需要处理，同时高阶边缘参数仍需独立数据验证；这些比较不改变原判定，也不构成部署验收。

下一步先增加照明、确认棋盘硬板平整，另建目录补拍20–30张，重点补足四角/左边缘、近距离大棋盘及绕水平和竖直轴的倾斜。新数据先独立验证候选模型，再决定合并重算。当前工具检查的是已有机载针孔模型，补拍后仍可能判定false；不要以反复拍到false消失为目标。完整数值、角点总览及补拍命令见[本次诊断](../artifacts/hardware-calibration/diagnostics-20261114/README.md)。

2026-11-14 20:26第二批已成功采集20张，目录`artifacts/hardware-calibration/check-20261114-202604/`。本批次训练RMS0.525 px、内部固定留出P95 0.819 px满足图像误差门槛，但最大去畸变位移51.57 px，仍拒绝现有无去畸变四参数路径。用首批固定K、D在新20张独立采集图上验证，P95：无畸变2.522 px，k1/k2为1.037 px，k1/k2加切向为1.009 px，默认五参数1.017 px；跨批次仍略超1.0 px，不得称部署通过。现有51张均保留，可转入畸变校正软件适配和误差定位，无需立即再重复同样采集。完整证据见[第二批与跨批次验证](../artifacts/hardware-calibration/check-20261114-202604/diagnostics/README.md)。

### 3.5 畸变模型与实时距离检查（本地台架，2026-11-14）

**当前收尾决定：** 用户完成棋盘32/50/100 cm及实际灯条50/100 cm复核后明确表示“我觉得标定可以了”。本轮相机标定结束，接受现有参数用于台架使用，不再要求追加四周采样或重拍棋盘。采用`artifacts/hardware-calibration/bench-model-20261114/camera_model_raw10_640x480`，灯条50/100 cm中位数偏差分别−0.60%/+1.30%。完整数据、已知误差和用户接受决定见同目录`range-summary.md`。下文保留测试过程；补充检查为按需要开展的后续项目，不是本轮完成条件。22:58已按用户要求完成板端台架安装和加载验证，见第4节；原自动验收结果和运行保护未修改。

当前51张图已生成`artifacts/hardware-calibration/bench-model-20261114/`，固定k3=0、保留k1/k2/p1/p2。全量训练RMS为0.538 px，两个跨批次P95为1.115/1.009 px，仍未满足1.0 px要求，`approved_for_policy=false`。不需要为此立即重复原来的采集流程。重建候选时选择新目录：

```sh
.venv/bin/python -m tools.prepare_camera_bench \
  --images artifacts/hardware-calibration/images \
  --images artifacts/hardware-calibration/check-20261114-202604/images \
  --out artifacts/hardware-calibration/bench-model-new \
  --mode raw10 --columns 9 --rows 7 --square-mm 20
```

保持预览运行，棋盘完整入镜、停稳。以下以**镜头光心到棋盘中心的直线距离约30 cm**为参考，检查会追加日志，不重新拟合内参：

```sh
MODEL=artifacts/hardware-calibration/bench-model-20261114/camera_model_raw10_640x480
.venv/bin/python -m tools.check_camera_range \
  --target chessboard --model "$MODEL" --mode raw10 \
  --preview-url http://127.0.0.1:8765 --distance-m .30 --seconds 8 \
  --columns 9 --rows 7 --square-mm 20 \
  --snapshot artifacts/hardware-calibration/bench-model-20261114/board-check.png \
  --out artifacts/hardware-calibration/bench-model-20261114/range-checks.jsonl
```

输出包括斜距中位数和相对参考距离的偏差；原始日志还保存光轴深度、棋盘中心相机坐标、重投影P95及模型哈希。`No complete chessboard`表示本帧没有完整识别，不能当作距离值。截图按浏览器方向旋转180°，计算始终使用未经旋转的原始像素。近距离先确保10×8个方格和四周白边完整入镜；靠画面一侧时先移回中央。环境暗时增加均匀照明。

22:14现场复核：棋盘完整入镜，但RAW亮度仅0–40/255，直接SB检测失败；同一帧线性亮度拉伸后完整识别63角点。工具现统一使用`detect_chessboard`：原图SB失败后尝试亮度拉伸，只调整检测输入，不改变像素坐标或保存原图；距离工具失败提示改为`Chessboard not detected`并附亮度范围，不再把检测失败直接归因为棋盘不完整。修复后当前棋盘连续10/10帧识别，中心斜距中位数0.304400 m，范围0.304336–0.304482 m；相对用户“约30 cm”的参考偏差+1.47%，只说明尺度大致一致，不是精确误差验收。证据`artifacts/hardware-calibration/detection-debug-20261114-221430/`及`bench-model-20261114/range-checks.jsonl`。已有51张报告未自动重算，板端曝光和程序未改。

22:20用户纠正实际距离为32 cm。该次15/15帧有效，中位数0.304464421 m，按32 cm参考应为−1.5536 cm/−4.8549%；原输出+1.488%使用了30 cm参考，不能继续引用为真实精度。更正记录追加在`bench-model-20261114/range-reference-corrections.jsonl`，原始样本未覆盖。该点只接近5%静态粗筛边界，尚不能证明多距离准确，也未改变跨批图像门槛未过的事实。

棋盘距离使用PnP和20 mm格长，只能检查比例是否大致一致，不能替代灯条测距验证。尺量应记录镜头到棋盘中心的直线距离、测量基准和误差。下一步在0.32/0.5/1 m等能稳定识别的距离各测一次，`--distance-m`填实际尺量值；随后换成135×125 mm目标及两条56 mm灯条，用`--target lamps`、相应`--distance-m`、`--position center|left|right|top|bottom`追加检查。灯条路径先运行`make -C onboard all`。

本地`onboard/camera_model.c`对检测器给出的灯条端点做Brown-Conrady逆投影，重算中心射线及灯长距离代理；不重映射整幅图像或修改检测器、RAW转换。灯长代理仍受目标倾斜、光晕和端点误差影响。`camera_geometry_probe`只处理文件，不连接相机或UART。检查工具必须接入相同模式/焦点的预览；现有预览协议没有来源模式字段，工具不能自动证明RAW/NV12模式一致。

模型文本格式为版本、来源模式、尺寸、`bench`阶段以及9个参数：

```text
DRONE_CAMERA_V1 raw10 640 480 bench
fx fy cx cy
k1 k2 p1 p2 k3
```

新运行程序显式支持`--camera-model PATH`，与四个`--fx/--fy/--cx/--cy`参数互斥。新`camera_config.sh`优先查找`camera_model_${CAMERA_MODE}_640x480`，存在但无效时拒绝启动；不存在时保留旧四参数路径。**bench模型始终保持camera_calibrated=0，不允许策略接管**，不能把它改名当四参数文件安装。新程序、配置和当前模型已在第4节的台架流程中安装到板端。当前51张数据使用该畸变模型路径，不使用历史四参数安装命令。

验证：`make -C onboard all test`、`.venv/bin/python -m tools.test_camera_calibration`、`.venv/bin/python -m tools.test_camera_range`、`python3 tools/test_rotated_geometry.py`和`make -C onboard arm`。新增覆盖1215条逆投影射线、36组理想灯条姿态、195条OpenCV/C射线对照、9组已知棋盘姿态、坏模型拒绝及bench输出保护；它们验证软件计算，不能替代实测距离或飞行验收。

## 4. 仅在台架安装内参，并复核距离

### 4.1 当前畸变模型：已完成安装与加载验证（2026-11-14 22:58）

本轮第四步已完成：用户接受的参数和支持畸变校正的新程序已安装；常驻服务启动、预览重开均实际加载该模型，之前的棋盘及灯条距离复核结果保留。安装文件为：

- `/oem/drone/drone_shadow`：支持灯条端点逆投影的ARM程序。
- `/oem/drone/camera_config.sh`：按RAW10/640×480选择模型。
- `/oem/drone/camera_model_raw10_640x480`：本次接受的K/D模型，SHA256为`b09eeddaaffbbccbe8d026d885058040d95ed172028ad8206f130a7b78b996f1`。
- `/oem/drone/camera_geometry_probe`：离线ARM复核工具，只读输入图像，不连接UART或相机。

验证结果：四个文件本机/板端哈希一致；运行参数实际包含`--camera-model /oem/drone/camera_model_raw10_640x480`。状态显示`camera_model_loaded=1`、`camera_model_stage=bench`、`camera_geometry_valid=1`，640×480 RAW10。同一原始帧的本地与ARM离线测距分别为0.445350766/0.445350498 m，差约0.000000268 m；这是数值一致性检查，该帧没有另做尺量。板端实时测距约0.445–0.449 m，帧号持续增加。常驻服务验证约70 FPS；恢复预览后本轮约40 FPS。预览地址为启动时打印的Windows/WSL地址。

**加载完成看`camera_model_loaded=1`。** 当前文件是用户接受用于台架的`bench`模型，`camera_calibrated=0`表示策略输出批准仍被保留，不表示模型没有加载。第四步的台架安装和加载检查已完成，不通过改成1来替代独立的策略/飞行验收。相机14°射线、仿真和新策略同步也已完成，成绩与边界见第9节。

可直接检查：

```sh
python3 tools/board_ssh.py 'cat /tmp/drone-preview.status'
python3 tools/board_ssh.py 'sha256sum /oem/drone/camera_model_raw10_640x480'
```

预览状态应为`mode=shadow`、`output_enabled=0`，并有上述模型/几何状态及`camera_range_m`。常驻服务状态在`/tmp/drone-policy.status`；预览会暂停它，因此预览期间该文件可能是服务停止前的快照，应以预览状态为准。

原程序和配置保存在`/root/drone-camera-releases/camera-model-20261114-225824/previous/`。`/oem`空间不足导致首次暂存上传停止，运行文件未替换；该次暂存移到系统分区保留，随后使用系统分区备份/暂存完成安装，没有删除旧版本。需要回滚时先退出预览，然后执行：

```sh
python3 tools/board_ssh.py /root/drone-camera-releases/camera-model-20261114-225824/rollback.sh
```

回滚恢复原程序/配置，并移除本次首次新增的模型和离线工具，再启动原常驻服务。完整清单、哈希、服务/预览状态、ARM对照、截图和回滚路径见`artifacts/hardware-calibration/deployment-20261114-225824/`。已通过C全回归、标定/距离Python测试、旋转几何回归及ARM构建。安装未修改检测器、RAW转换、权重、飞控配置或相机安装角。

### 4.2 历史四参数安装流程（当前模型不使用）

<details>
<summary>仅适用于独立通过原针孔判据的四参数报告；本轮已使用4.1的畸变模型路径，请勿重复执行</summary>

保持拆桨、ARM关闭、AUX4低/中档。以下操作把通过报告的四参数文件安装到板端，**不会更改或验收14°观测适配**。若你用了`result-recheck`，下面两个`result`路径也要对应改为`result-recheck`。

```sh
.venv/bin/python -c 'import json,sys; r=json.load(open(sys.argv[1])); assert r["runtime_pinhole_accepted"] and r["mode"]=="raw10" and r["image_size"]==[640,480], "标定未通过或模式不符"' "$CAL_DIR/result/report.json"
```

只有上一条成功才继续：

```sh
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
scp -O "$CAL_DIR/result/camera_intrinsics_raw10_640x480" \
  root@172.32.0.93:/oem/drone/camera_intrinsics_raw10_640x480.pending
```

确认`scp`成功，再执行原子替换；已有内参会留有带时间后缀的副本：

```sh
python3 tools/board_ssh.py 'set -eu; cd /oem/drone; if [ -f camera_intrinsics_raw10_640x480 ]; then cp -p camera_intrinsics_raw10_640x480 "camera_intrinsics_raw10_640x480.previous-$(date +%s)"; fi; mv camera_intrinsics_raw10_640x480.pending camera_intrinsics_raw10_640x480; chmod 644 camera_intrinsics_raw10_640x480; sha256sum camera_intrinsics_raw10_640x480'
sha256sum "$CAL_DIR/result/camera_intrinsics_raw10_640x480"
```

两端哈希应相同。重新运行第3节的`live_preview.py`，另一个终端检查：

```sh
python3 tools/board_ssh.py 'cat /tmp/drone-preview.status'
python3 tools/board_ssh.py 'tail -10 /tmp/drone-preview.log'
```

确认`camera_calibrated=1`及640×480 RAW模式。此标志只说明四参数已加载，不代表距离、安装角或飞行标定通过。预览以`shadow`模式运行，适合继续静态检查。

距离复核按以下操作，记录到`$CAL_DIR/range-check.csv`（手工建立，列为`位置,实测距离m,日志z_m,lamp_pair,lamp_px,备注`）：

1. 使用已量过的135×125 mm台架板和56 mm灯条，板面尽量正对相机。先把目标中心放在光轴附近，再移到视场左/右/上/下。
2. 在能稳定识别的近、中、远距离各测一次，例如0.5、1、2 m；以**相机光心到目标中心的直线距离**为尺量值。可用距离取决于现场实际识别效果。
3. 每个位置停稳至少5秒，运行上面的`tail`命令，记录数条有效日志的`z`、`lamp_pair`和`lamp_px`。当前日志约每120帧一条。灯条距离公式先估光轴深度再转为斜距，不能把倾斜视角下的机头前向距离当成同一个量。
4. 检查距离是否随尺量距离单调增加、是否在视场边缘出现系统偏差、同一位置是否明显跳动。可先以静态相对误差≤5%作为排查目标；这只是台架初筛，不能证明140 mm门洞下足够精确。保留每点原始数据，几毫米级穿越余量还需闭环误差预算。

若明显不符，先核对灯条实际长度、焦距/模式、目标倾斜和灯光光晕，不改检测阈值来掩盖标定误差。退出预览后继续保持策略停止。

若要撤销**首次安装**（原来没有当前模式内参），退出预览后运行：

```sh
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
python3 tools/board_ssh.py 'set -eu; cd /oem/drone; mv camera_intrinsics_raw10_640x480 "camera_intrinsics_raw10_640x480.rejected-$(date +%s)"'
```

若原来已有内参，先列出备份：

```sh
python3 tools/board_ssh.py 'ls -l /oem/drone/camera_intrinsics_raw10_640x480*'
```

选择本次安装前生成的`previous-时间戳`文件，下载到本机核对后恢复；下面的`实际时间戳`必须替换为列表里的数值：

```sh
scp -O root@172.32.0.93:/oem/drone/camera_intrinsics_raw10_640x480.previous-实际时间戳 \
  "$CAL_DIR/intrinsics-before.txt"
cat "$CAL_DIR/intrinsics-before.txt"
# 确认下载成功、内容是原来的fx fy cx cy，再继续
scp -O "$CAL_DIR/intrinsics-before.txt" \
  root@172.32.0.93:/oem/drone/camera_intrinsics_raw10_640x480.pending
```

确认上传成功后，重复第4节的原子替换命令，最后重开预览检查。整个恢复过程都在预览/服务停止时完成。

</details>

## 5. 标定飞控姿态、核对电压和物理轴向

1. 关闭预览，确认策略停止，再用iNAV Configurator连接飞控。先用CLI的`diff all`和`dump`导出完整配置，保存到本次目录；保留实际profile和固件版本。
2. 在Configurator的传感器/校准页面，按当前iNAV版本界面完成加速度计校准（界面要求的各面保持静止）。装机水平放置后检查姿态，再分别抬机头、右倾、转机头，确认界面模型跟随真实飞机运动；不一致先查飞控安装方向/轴映射。
3. 保留正确的飞控安装补偿。当前记录`align_board_pitch=-5`，它与相机上仰14°独立；不要为“让相机角度相同”而改飞控配置。
4. 插入正常1S电池，用万用表量电池接头电压，对比Configurator的VBAT；按Configurator当前版本的电压计比例设置校准。用两三个正常工作电压点复核，记录误差，别以USB供电的0.66 V作校准点，也别刻意过放电池。电流计需独立电流表/充电量参考才能校准。
5. 断开Configurator，开预览，用`cat /tmp/drone-preview.status`检查`battery_cells=1`、`battery_volts`与仪表相符、遥测持续刷新。有效电压须为1S且在2.5–4.5 V保护范围内；这个范围是软件拦截边界，不是推荐放电范围。

需要保存板端独占UART的只读profile回读时，先退出预览，运行：

```sh
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
python3 tools/board_ssh.py '/oem/drone/fc_setup --read-adaptation' > "$CAL_DIR/fc-readback.txt"
cat "$CAL_DIR/fc-readback.txt"
```

此前回读为expo/yaw expo=80、roll/pitch rates=70、yaw rate=60、deadband=2/2。用户报告拆桨检查物理轴向正确；iNAV离散曲线和RC反算已有软件回归。定制固件与参考曲线完全一致及真实角速度闭环响应仍需有约束台架/黑匣子对照验证，不要把静态转动检查当成响应精度验收。

## 6. 拆桨验证AUX4、失联与人工夺回

运行`live_preview.py`，用另一终端反复读取`/tmp/drone-preview.status`；预览为shadow，不发送策略控制。ARM始终关闭。

| 你要做的动作 | 应检查的结果 |
|---|---|
| 遥控器正常连接，AUX4低/中档 | Configurator中AUX4为900≤PWM<1800；状态`override_active=0`、`angle_active=1` |
| 切AUX4高档 | 1800≤PWM<2100；`override_active=1`、ANGLE退出 |
| 立刻切回低/中档，重复数次 | 每次Override退出、ANGLE恢复；核对切换延迟和档位稳定性 |
| 拆桨且未ARM时关闭发射机，再开机 | 板端观察`fc_failsafe=1`及恢复；Configurator核对接收机failsafe行为。接收机若配置为hold却不报失联，本项不通过 |

不要同时开Configurator和预览，分别检查PWM范围与板端模式位。把每档及失联前后的状态保存到本次目录：

```sh
python3 tools/board_ssh.py 'cat /tmp/drone-preview.status' >> "$CAL_DIR/mode-check.txt"
```

这一步只验收模式信号链；用户报告拆桨AUX4/失联检查正确。真实输出状态下的人工夺回仍需受控试验，不能据此称空中夺回已通过。当前丢目标保护是**中立方向＋最低油门**，没有已验证的悬停、降落或穿门后交接功能。

## 7. 补全推力与响应测量

要测完整推力曲线，使用专用推力台或可靠约束的整机总推力固定架，按设备规范装桨、隔离桨盘并操作；记录**实际电压、命令类型/数值、稳态总推力N、时间戳、桨和电机型号**。在正常电池工作范围取多个电压点和多个油门点，做升/降阶梯及重复测量，检查滞后、温升和饱和。秤读数若为克力，转N时乘`0.00980665`。

仓库目前没有可直接运行的自动推力台控制程序；用推力台自带采集软件导出CSV并放入本次目录。单电机测量要明确注明，不能把它称为带机架/电池的整机实测。ESC电机测试命令、iNAV原始RC油门和策略牛顿动作是三种输入，必须注明测量链路。

没有推力台时，先做第8节的温和手飞，只得到**局部IMU推力代理和闭环有效响应**。当前逆映射的实测日志覆盖仅RC1588–1776 μs、3.04–3.41 V；最大推力2.8 N和区间外延拓仍是假设，不能标记“完整推力已校准”。s44屏蔽推力效率输入，`k_hat=1`不是在线估计。

## 8. ANGLE手飞采黑匣子

本节是熟练操作者的**人工ANGLE飞行**。前面姿态、接收机、正常电压检查通过后再做；14°适配与台架部署已完成，但策略尚未通过足以支持自主飞行的验证，仍不得切高档交给策略。飞行前退出预览，停策略服务；RV1103重启会自启服务，若重启须重新停：

```sh
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
python3 tools/board_ssh.py /oem/drone/status_policy.sh
```

在Configurator中核对黑匣子存储空间、解锁开始记录及上锁后延录设置。先备份旧日志，保留`ACC`、`ATTI`、`RC_DATA`、`RC_COMMAND`、`MOTORS`、gyro、目标角速度、电压和模式字段。下方历史附录有曾使用的CLI，但记录频率曾出现配置与日志头不一致，不直接把旧名义频率当当前实际值。

先拆桨做5–10秒ARM短录，上锁后至少等10秒再断电，下载并解码验证时间连续、字段齐全、无大量丢帧，估算剩余空间够不够。然后装桨，按熟悉幅度完成以下人工动作，AUX4一直保持ANGLE档位：

1. 静止3–5秒，起飞离开明显地效后悬停10–15秒。
2. 3–5组温和“增油上升→悬停→减油下降→悬停”，每段约1–2秒。
3. 分别做roll、pitch、yaw小幅往返，各3–5组，回中后留恢复段。
4. 结束前悬停约10秒，正常落地上锁，继续供电至少10秒。

用 **iNAV Configurator的Blackbox页面下载原始日志**，用兼容iNAV日志的Blackbox Explorer/decoder导出带完整字段名、单位和日志头的CSV；若工具不支持该定制固件，先保留原始文件解决兼容性，不强行按别的版本单位解析。保存原始`.BFL/.BBL`、CSV、日志头、飞行视频，以及每个动作/起飞/落地/碰撞的时间说明。保留当天质量、profile、电池与风况。两段可用飞行分别作拟合与留出验证。

**新日志没有通用的一键拟合入口。** `tools/fit_thrust.py`固定109 g、文件名`flight-03.01.csv`/`flight-04.01.csv`及旧日志截取终点24.376/37.910秒，不能仅换目录就拟合新飞行。新数据须先按实际飞行段确定离地/落地/异常边界，核对CSV量纲和字段，再适配分析。若只要复现旧两段结果，运行：

```sh
.venv/bin/python -m tools.fit_thrust \
  --logs artifacts/blackbox-flight-20261112 \
  --out "$CAL_DIR/old-flight-fit-reference"
```

产物是`rc-thrust-fit.json`，不是本次新测量结果。ANGLE的摇杆→gyro包含自稳外环，分析角速度内环应对照`axisRate`与`gyroADC`；电机命令不是RPM或直接推力。MTF02光流/测距虽已安装，仍需与尺量高度和已知水平位移对照，检查尺度、方向、质量及更新时间，`navVel`峰值不能当速度真值。

## 9. 测时序，整理交付记录

拆桨、ARM关闭、AUX4低/中档、退出预览和Configurator后，才启动常驻服务做60秒负载记录：

```sh
python3 tools/board_ssh.py /oem/drone/start_policy.sh
python3 tools/board_ssh.py /oem/drone/status_policy.sh
python3 tools/benchmark_board.py --seconds 60 --out "$CAL_DIR/benchmark.json"
python3 tools/board_ssh.py 'cat /tmp/drone-policy.log' > "$CAL_DIR/policy-log.jsonl"
python3 tools/board_ssh.py /oem/drone/stop_policy.sh
```

此前参考值是相机约69 FPS、策略/RC确认约68 Hz；看`benchmark.json`的掉帧增量、通信错误、帧率及进程是否重启，检查遥测新鲜度。性能计数是运行诊断，不是曝光到电机的总延迟。

要测总延迟，需要一个同时能在图像与外部记录中识别的同步事件，例如LED阶跃，配合外部高速视频/逻辑采集和飞控日志；先对齐相机/板端/飞控时钟，再分解曝光读出、处理、MSP和执行响应。仓库目前没有完成这个跨设备测量的一键程序，默认稀疏日志也不足以独立完成它；尚未测得时在记录表明确写“未测”，保留47–63 ms为仿真假设。

完成后，本次目录应有：测量表、棋盘原图和报告、导出的内参、距离复核CSV、飞控配置/回读、模式检查、电压对照、原始黑匣子/CSV/视频、负载记录；推力台及同步延迟数据按实际完成情况填写。`artifacts/`不进Git，需另行备份。

转入自主飞行前，还要完成以下软件/受控验证，不能用“内参已加载”代替：

- 14°同步已完成：活动配置`cfg/hardware-current.json`记录110 g、90 mm轴距、45 mm桨、65 mm厚度、110 mm保守外廓、光心前25/上20 mm及RAW640标定K/D；机载`hardware_config.h`与C射线转换一致。训练策略、回放/报告及默认硬件配置均已更新。旧109 g/12°实验保持原样。
- 当前正式评估在固定测试种子98765/98766/98767、各2048回合、fresh start、完整840步/12秒下进行。按SEL1234/n512选出的s55/round5成功2530/6144（41.18%，测试种子样本标准差0.88个百分点）；冻结s54同条件2203/6144（35.86%），冻结s44同条件2455/6144（39.96%）。s55以s54初始化、在修正后的识别板/灯条几何上重新采集DAgger标签，round0+8轮、训练种子55。测试种子不是独立训练复现；碰撞仍占主要失败，不代表实飞通过。第一版面积测距的s54/41.00%保留为历史；历史12°的73.93%也不能套用。
- 机载策略携带训练角度、质量、光心偏移、K/D、识别板和灯条几何元数据；错配时拒绝推理。256组C前向最大误差1.043e-6。2026-11-15 00:30:16完成最终受保护台架部署：`hw110_14deg_lamp56_temporal_s55_r5`、`camera_tilt_deg=14.0`、`mass_kg=0.110`、`policy_valid=1`、模型加载成功。`camera_model_stage=bench`、`camera_calibrated=0`，未ARM、未接管、未飞；部署前服务停止，验证后恢复停止。回滚目录`/root/drone-camera-releases/current-policy-20261115-003011/`，证据`artifacts/hw110-14deg-lamp56-20261115/deployment-20261115-003011/`。
- 完成定制飞控/角速度映射的动态响应对照、完整推力范围与总延迟测量；在受控条件下检验真实输出的人工夺回及丢目标/穿门后交接方案。
- 软件实现改动后按[项目约定](../AGENTS.md#修改与验证)运行相应回归，使用[部署工具](../tools/deploy_onboard.py)备份/回滚后更新。相机内参文件需按第4节单独安装，该工具只部署二进制。

本手册记录了本轮ARM构建、受保护策略更新和自动回滚路径；相机bench模型、检测器、飞控配置及输出保护均未放宽。自主接管和飞行验收仍未完成；当前部署保护及限制见[机载说明](../onboard/README.md)。

<details>
<summary>历史测量、手飞字段和12°训练记录（需要复现时展开）</summary>

以下保留2026-11-12至13的原始阶段记录。文中的“当前/尚未接入/本轮”指各段记录当时的状态；其12°设置是历史条件，不能用来覆盖现在的14°实物。历史部署当时使用109 g时序s44；当前110 g/14°/s55状态与操作以本文上半部为准。

## 640×480／70 FPS同步仿真复测（2026-11-13）

本次评估配置`cfg/hardware-109g-raw640-70fps.json`使用12°相机pitch，同步分辨率、处理宽及70 Hz控制周期，同时保留机载33.3 ms物理观测历史和完整47–63 ms延迟。horizon由360改840以保留12秒时长。109 g、110 mm保守外廓及140×140 mm净开口保持不变。

冻结既有权重后，TEST98765/98766/98767、每种子2048、fresh start、完整840步：

| 权重与执行器条件 | 合计成功次数 | 平均成功率 |
|---|---:|---:|
| 当前机载旧权重，线性RC | 0/6144 | 0.00% |
| 109 g MLP s25，日志推力补偿 | 2734/6144 | 44.50% |
| 时序候选s43，日志推力补偿 | 4441/6144 | 72.28% |
| 先前按SEL1234选定的时序s44，日志推力补偿 | 4542/6144 | 73.93% |

s44三个种子分别74.02%/74.90%/72.85%，样本标准差1.03个百分点；合并Wilson 95%区间72.81%–75.01%。该模型合计1598次碰撞、4次超时，近距1.5–3 m独立分段608/1024成功（59.38%）。它关闭推力补偿后在seed98765仅3/2048成功；MLP关闭补偿为0/2048。因此不能只更新相机或替换权重后引用补偿条件下成绩。

同seed98765的时序s44对照：320/30为47.85%，640/30为71.39%，640/70为74.02%；这些单种子对照只作诊断，不证明小幅帧率增益稳定。本轮没有重新训练或替换机载模型。旧日志对象1350/2048及RAW320两个候选历史计数精确复现；70 Hz的观测和时序历史均通过Python/C一致性检查。内参、噪声、连续丢帧与连续扫掠碰撞等未测/未建模项仍保留，成绩属于仿真。

详细报告及19组评估、4组分段、配置/源码哈希见`artifacts/camera640-70fps-sim-20261113/report.md`和`results.json`。复现入口与配置含义见[训练说明](training.md)。

几何预检查入口：

```sh
.venv/bin/python sim/preflight_check.py --help
.venv/bin/python sim/preflight_check.py
```

仓库目前没有自动化推力台或完整端到端延迟测量程序。新增相机内参采集/求解工具`tools/calibrate_camera.py`，下节说明其输入和验收边界。

## 当前模式内参采集与求解（2026-11-13）

采集/求解工具已实现；当时没有真实棋盘图，未生成或部署内参。最新可执行步骤见上方第3、4节。合成已知相机、退化视图和畸变拒绝回归见`tools.test_camera_calibration`。

## 手动飞行黑匣子采样准备（2026-11-12）

本次用户使用 **ANGLE 自稳模式**，用于辨识硬件，不进行策略接管或穿门。摇杆到姿态的ANGLE外环、飞控角速度内环、推力响应须分别分析；不能把ANGLE下的摇杆→gyro关系当作纯角速度模式的rates/expo映射。

用户补充实测：总重109 g、轴距90 mm、含螺旋桨扫掠范围的整机最大边长110 mm；本次电池为1S、550 mAh。两段手动飞行在本次记录设置之后完成，第一段末端碰撞已由用户确认。不要用上述边长反推未测桨直径，也不能假设任意yaw都能通过140 mm门。109 g静态悬停所需总推力约1.069 N，未包含机动和气动力；原2.8 N最大推力仍未实测。

### 已读取的硬件与配置

- 实机CLI：`INAV/BETAFPVG473 10.0.0`，构建日期2026-10-17，版本短哈希`7e2d65a5`；MSP板标识仍是BFG4。
- BMI270 gyro/acc，`looptime=500 us`，PID任务约2 kHz。`acc_lpf_hz=15`、`gyro_main_lpf_hz=60`，均为当前飞行配置，采样准备不改变这些滤波设置。
- 黑匣子：16 MiB SPIFLASH，准备前已使用3,096,576字节，剩余13,680,640字节；旧日志保留，不擦除。
- 已有VBAT与ADC电流计配置。USB供电读到的0.66 V不是电池飞行电压；上电池后需与万用表对照，电流计需校准后才能作为真实电流使用。
- 未配置GPS或气压计；rangefinder/opflow设置为MSP。配置和`OK`字样不能证明已有有效距离/速度测量，分析时必须查数据来源、新鲜度和有效性。
- 完整CLI会话、修改前后全部profile配置和MSP模式回读保存在`artifacts/blackbox-preflight-20261112/`。当前构建的版本哈希未能从上游公开仓库获取，字段语义以实机日志头为准，10.x源码仅作对应参考。

### 必须保留的字段

| 数据 | 黑匣子字段/开关 | 用途与限制 |
|---|---|---|
| 采样时间、循环编号 | `time`、`loopIteration` | 实际采样率、丢帧及延迟分析；不能只看配置名义频率 |
| 飞控目标角速度 | `axisRate[0..2]` | 与实际gyro对照估计角速度闭环响应；不是摇杆PWM |
| 实际角速度 | `gyroADC[0..2]`；`GYRO_RAW`另记`gyroRaw` | 内环跟踪、方向、振动；滤波后和原始量分开处理 |
| 加速度 | `ACC`→`accSmooth[0..2]` | 推力/质量与姿态补偿；记录的是比力，不能直接当世界系平移加速度 |
| 原始加速度辅助 | `debug_mode=ACC`→`debug[0..2]` | 10.x源码为校准、安装旋转及软件滤波前的传感器ADC；分析先核对该构建日志、量纲和轴向，不能直接替代机体系加速度 |
| 姿态 | `ATTI`→`attitude[0..2]` | roll/pitch/yaw与坐标检查；保留原始日志头以正确转换单位 |
| 主通道RC | `RC_DATA`、`RC_COMMAND` | 主通道接收值与处理后命令；`rcCommand`既不是原始PWM，也不是目标角速度 |
| 四电机命令 | `MOTORS`→`motor[0..3]` | 混控、饱和、油门到加速度的响应；这是ESC输入命令，不是实测RPM或推力 |
| PID项 | `axisP/I/D/F` | 控制饱和、积分与响应解释；零D等字段可能按条件省略 |
| 电池、电流 | `vbat`、`amperage`，按硬件条件记录 | 推力随电压变化；ADC/虚拟电流值未经校准不能当作独立测量 |
| 模式和接收状态 | `flightModeFlags`、`activeFlightModeFlags`、`failsafePhase`、`rxSignalReceived`、`rxFlightChannelsValid` | 慢帧记录，按模式分段，不当作高频同步信号 |
| 导航估计（已有开启） | `NAV_ACC`、`NAV_POS`→`navAcc/navPos/navVel` | 仅在外部测距/光流来源有效时辅助；内部惯导积分不是独立真值 |

标准`rcData`/`rcCommand`只记录四个主通道，**不包含AUX4原始PWM**。模式标志可辅助判断模式；若要验证精确AUX阈值，需另录接收机全通道或专门调试字段。黑匣子本身也不记录RV1103图像、识别结果和MSP传输时间。

### 本次记录设置

在未解锁状态，暂停策略服务、备份完整配置后，仅调整记录设置：

```text
set blackbox_rate_num = 1
set blackbox_rate_denom = 4
set blackbox_arm_control = 10
set debug_mode = ACC
blackbox -PEAKS_R
blackbox -PEAKS_P
blackbox -PEAKS_Y
save
```

`BLACKBOX`功能、`SPIFLASH`和所需`ACC/ATTI/RC_DATA/RC_COMMAND/MOTORS/GYRO_RAW/NAV_ACC/NAV_POS`原本已开，保留。500 us循环下名义记录约500 Hz；实际以解码时间戳为准。`blackbox_arm_control=10`表示解锁开始、上锁后再录10秒，不是开机即记录。关闭动态陷波峰值记录是为了给本次辨识数据留空间，不改变陷波或控制参数。`debug_mode`从NONE改ACC只用于本次原始加速度辅助采样。

**飞后复核纠正**：上述配置会话曾回读`rate_denom=4`，但两段新日志头均为`P interval=1/2`，飞后MSP2只读回读也确认当前`rate_denom=2`。原因尚未确定，本轮未再次更改；不能把500 Hz称为已生效。实际平均记录965/967 Hz，时间戳中位间隔均1.034 ms。`debug_mode=ACC`、上锁延录10秒和所需字段已在飞后回读确认，详见`artifacts/blackbox-flight-20261112/blackbox-current-readback.json`。

配置保存和重启回读不能替代写盘验收。正式飞行前，由用户在拆桨条件下完成一次5–10秒解锁短录，保持飞机静止并做可识别的轻微姿态变化，然后上锁等待至少10秒再断电。检查新日志可下载、解码，头部包含上述关键字段，时间连续，`debug[0..2]`随姿态变化，实际采样频率符合预期，没有加速度削顶或大量丢帧。测量本次文件增长率，确认余量足够覆盖计划飞行及余量；不足时先导出旧日志，由用户另行决定清理，不能直接擦除。

### 一次ANGLE飞行如何安排

按操作者熟悉的幅度飞，不为数据改飞Acro，不要求满油门、极限姿态或飞行中关闭接收机。AUX4保留900–1800的ANGLE档位；高档仍绑定MSP Override，不能作为普通Acro档使用。本轮不测试空中策略接管或失联。

1. 解锁后起飞前静止约3–5秒，便于确定零偏和地面段；地面段不能用于拟合推力（有地面支撑）。
2. 起飞离开明显地效后，平稳悬停10–15秒，记录悬停油门、电压、姿态和比力。
3. 做3–5组温和的“增油上升→恢复悬停→减油下降→恢复”，每段约1–2秒，避免连续高油门；用于已覆盖工作区间的推力曲线及有效响应估计。
4. 尽量分开做roll、pitch、yaw小幅左右往返，每轴3–5组，幅度和节奏有适当变化；回中并留出恢复段。ANGLE下roll/pitch动作受自稳外环影响，用`axisRate→gyro`分析内环。
5. 若场地与熟练度允许，做温和的前进/后退与刹停；只有另有可信速度来源时，才用于阻力参数辨识。
6. 结束前再悬停约10秒，正常降落上锁，继续供电至少10秒。飞行时长按短录实测空间预算决定，不能保证所有动作可在一块电池或当前存储余量内完成。

### 黑匣子以外必须补充

- **准确起飞质量（克）**：含本次电池、RV1103、相机、线材和所有附件；电池型号/串数/容量、桨和电机型号、起飞前及落地后电压。
- **实机外形与安装**：含电池最大厚度、桨盘投影；相机相对机体/飞控的倾角和位置，IMU相对重心的偏移。当前`align_board_pitch=-5`是飞控安装补偿，不是相机12°倾角的实测值。
- **飞行段说明/视频**：记录动作顺序、使用的profile、风况、有无地效/碰撞/异常。保留原始`.BFL`/`.BBL`和完整日志头，不只交截图或裁剪后的CSV。
- **若需要精确阻力/轨迹**：提供同步、带尺度的外部位置/速度，例如可校验的光流+测距或外部跟踪；没有独立速度测量时，不能靠加速度积分宣称准确识别阻力。
- **相机与总延迟单独采样**：当前RAW10模式的标定图像、已知尺寸标定板、图像/曝光与检测时间戳、RV1103单调时钟、MSP发送/确认时间。飞控与板端时钟不共用，需同步事件及多点时钟对齐；不能将手飞黑匣子内的RC→gyro延迟称为相机→电机总延迟。现有机载服务默认约每120帧记一条日志且无完整跨设备同步信息，不足以完成该标定。

### 可辨识范围与后续产物

有准确质量、有效加速度/姿态与足够激励时，可以估计本次电压及动作覆盖范围内的油门→有效推力/质量关系、悬停点、`axisRate→gyro`闭环增益/滞后和有效延迟，并检查振动、轴向、饱和及电压衰减。加速度滤波、IMU偏置/偏心、气动力和地效必须纳入误差分析。不能把滤波延迟全部算作电机时间常数。

温和手飞不能可靠确定未覆盖的最大推力、完整电压范围、独立电机力矩/机体惯量或相机参数；无绝对质量只能得到推力/质量。后续用不同飞行段留出验证，将实测值及不确定度保存为独立硬件配置，再评估是否需要续训；当前`k_hat=1`仍不是已完成在线估计。

字段与命令参考：[iNAV 10.x黑匣子实现](https://github.com/iNavFlight/inav/blob/maintenance-10.x/src/main/blackbox/blackbox.c)、[字段开关CLI](https://github.com/iNavFlight/inav/blob/maintenance-10.x/src/main/fc/cli.c)、[记录设置](https://github.com/iNavFlight/inav/blob/maintenance-10.x/src/main/fc/settings.yaml)、[原始加速度调试位置](https://github.com/iNavFlight/inav/blob/maintenance-10.x/src/main/sensors/acceleration.c)。实际固件以本次备份和短录日志为准。

## 两段手飞初步分析（2026-11-12）

2026-11-13补充速度字段复核：沿用保守候选窗口，`navVel`水平合速度P50为0.951/0.910 m/s，P95为3.079/2.673 m/s，峰值4.779/5.057 m/s；≥4 m/s仅0.505/0.807秒。这是导航估计器记录，不是独立速度真值或硬件最大速度。测距值随飞行变化，不能因GPS关闭认定不存在外部辅助；用户随后确认已连接并使用MTF02光流＋激光测距，但不能保证数据准确；安装来源已确认，标定与测量新鲜度仍待独立核验。`navFlags=37`不直接表示光流质量或速度独立精度。本轮没有用这些峰值覆盖仿真`v0_max/v_work/v_cap`。完整范围、源码参考和复现见`artifacts/flight-speed-audit-20261113/report.md`；工具`tools/flight_speed_summary.py`，原始数据哈希与分桶时长见同目录`results.json`。

原始Flash已只读导出8,712,192字节，保留全部4条日志，SHA-256为`fd3720f72226981bff9bb46a4fca7c1742adb0a9f6be6d6a3f6be95fef85329c`；本次新飞行为第3/4条。完整原始文件、拆分BBL、解码CSV、日志头、分析脚本、模型与图在`artifacts/blackbox-flight-20261112/`，详细报告见该目录`analysis-report.md`。导出后策略服务已恢复，未发送ARM或擦除日志。

| 项目 | 第一段（log 3） | 第二段（log 4） |
|---|---|---|
| 记录时长（含起飞前/末端记录） | 36.196 s | 39.261 s |
| 平均记录频率 | 965 Hz | 967 Hz |
| 解码不可读损失 | 约14 ms / 0.04% | 约1 ms / 0.00%（四舍五入） |
| 电压最低/最高 | 3.04 / 4.11 V | 3.01 / 3.92 V |
| 近水平、低角速度、约1g候选稳态RC油门中位数 | 1663 us | 1663 us |
| 剔除末端异常运动的起点 | 24.876 s前再留0.5 s余量 | 38.410 s前再留0.5 s余量 |
| 原始加速度削顶 | 全段4帧，分析段0帧 | 全段7帧，分析段0帧 |
| 正常结束标记 | 有 | 无，末端可能被断电等截断；不能称完整飞行记录 |

拟合还保守剔除每段最初6秒，避免地面支撑和起飞瞬态。两段均为ANGLE，解码的failsafePhase始终为0；飞控日志日期错误地显示2041年，分析仅用相对时间和顺序。

- 已得到电压补偿的**局部有效推力代理**，基于`T≈0.109×accSmooth_z`、近水平/温和动作和较慢电机命令变化筛选。第一段拟合、第二段验证RMSE约0.068 N（代理均值的6.1%）；限定第一段电压/命令覆盖范围时约0.066 N。它依赖IMU比力及气动力可忽略假设，不是推力台独立测量，不能外推最大推力。系数、覆盖范围与验证见`local-thrust-model.json`。
- `axisRate→滤波gyro`的一阶滞后+延迟近似：roll有效tau+delay约19–20 ms，pitch约26 ms，第二段yaw约67 ms。roll的tau拟合触及1 ms下界，不能把tau和纯延迟的分解当成可靠硬件常数；yaw只有第二段有足够激励。第一段roll/pitch模型在第二段的R²约0.948/0.889。它们包含飞控控制器、限幅及gyro滤波，**不含相机和MSP链路，也不是电机独立时间常数**。
- 稳态候选段的接收机油门中位数两段均约1663 us（按1000–2000粗略归一化约66%摇杆行程），不能称66%最大推力。负载电压明显低于空载；ADC电流计未独立校准，电池/接插件压降需另行核对。
- 正常分析段中，至少一电机命令≥1990的采样比例约4.5%/5.6%，说明混控接近上限的情况已存在，不能据此推断总推力已达最大值或碰撞原因。

这批数据足以继续做动作映射和仿真硬件适配，但尚不支持直接放开自主飞行。仍需实测最大推力/更完整电压范围、机身厚度/桨直径、当前RAW模式相机标定、跨设备总延迟与有效速度来源。独立硬件仿真迁移和旧策略评估已完成如下；机载转换及模型尚未适配。

## 实测飞机参数的仿真评估（2026-11-12）

用户进一步确认飞控位于正中、相机pitch为12°。新增独立配置[`cfg/hardware-109g.json`](../cfg/hardware-109g.json)，保留历史`tuned.json`。本次只评估已有权重，没有训练或部署模型。

| 参数 | 本次处理 |
|---|---|
| 起飞质量109 g | 动力学质量改为0.109 kg；保留原±10%质量随机化 |
| 轴距90 mm | 保存为0.090 m；仿真为受控角速度模型，没有独立惯量模型，不能据此声称已拟合真实转动惯量 |
| 含桨扫掠最大边长110 mm | `collision_box_side=0.110`，采用110×110 mm保守方形棱柱投影；角落可能实际为空，不能当精确轮廓 |
| 飞控居中 | 与现有点质量/居中IMU假设一致；不推导相机也居中 |
| 相机pitch 12° | 与原配置一致，沿用原定义的正向上仰；相机前向偏移仍暂用20 mm |
| 1S 550 mAh | 保存硬件记录；仿真没有电池放电/压降模型，不能自动变成实测推力上限 |

门洞保持原任务140×140 mm。135×125 mm是识别用实心黑板，不是门洞；另做的该尺寸小门测试只作为假设敏感性分析，配置位于产物目录，不用于正式硬件配置。

尚未实测的参数保留原假设：最大总推力2.8 N、厚度20 mm、推力tau 20 ms、角速度tau 25 ms、总延迟55 ms，以及阻力、视场、相机偏移和感知噪声。`prop_dia=40 mm`仅保留为旧值，方形包围盒启用时不参与碰撞轮廓。黑匣子的局部PWM推力代理不能直接替代仿真的物理牛顿动作；`axisRate→滤波gyro`有效延迟也没有被重复叠加到相机总延迟中。

评估使用CUDA/RTX 4060 Ti、TEST_SEED=98765、fresh start (`informed_p=0`)、每模型n=2048、起点1.5–15 m、完整360步（约12 s）。保留原域随机化、延迟抖动和仿真在线`k_hat`，原配置与硬件配置使用相同随机数。三个权重来自不同训练种子，不是这次重新训练。全部8组浮点数组核对确认当前机载`policy.h`精确对应`rec192_s1_r7.pt`。

| 既有模型 | 原60 g配置 | 仅改109 g质量 | 109 g/90 mm/110 mm硬件配置 |
|---|---:|---:|---:|
| rec192_s1_r7.pt（当前机载权重） | 97.31%（1993/2048） | 0/2048 | 0/2048 |
| h192near_r22.pt | 97.02%（1987/2048） | 0/2048 | 0/2048 |
| rec192_s2_r8.pt | 97.51%（1997/2048） | 0/2048 | 0/2048 |
| 三模型均值±样本标准差 | 97.28%±0.25个百分点 | 0% | 0% |

当前机载模型还按1.5–3、3–6、6–11、11–15 m各1024次、种子98772、完整360步评估；硬件配置四段均0成功。0/2048是本次有限样本观察，不是数学上证明所有起点成功概率都为零。

早期轨迹诊断：109 g静态悬停约需1.069 N，而旧策略在第1秒的推力命令中位数约0.642 N，实际竖直推力/重量中位数约0.590；相对起点高度中位数下降1.536 m。相同测试的原配置高度中位数下降0.045 m。质量消融已复现0成功，支持重量/动作尺度失配是当前直接问题；不能把这次全部失败归因于110 mm保守碰撞盒，也不能由此断言真实飞行最大推力不足。

使用真实状态且按新质量计算动作的几何专家（非部署策略）在同一全距离n=2048测试中，原配置与硬件配置均2048/2048成功。成功穿越平均最小边缘余量由约22.79 mm降至12.04 mm。这仅证明当前简化模型内任务可解，不能作为实机自主成功率。

产物在`artifacts/hardware-sim-20261112/`：`results.json`含有效配置、权重哈希、统计、距离分段和源码哈希；`deployed-weight-match.json`为权重匹配；`early-flight-diagnostic.json`及对应脚本为早期轨迹；`expert-reference.json`为专家参考；`evaluation-source/`保留实际评估使用的源码快照。旧环境在最后一步穿门时可能同时标记crossing和timeout，原始标志保留，另给出互斥的`timeout_only`；成功率不受影响。环境没有地面碰撞，离门很远的平面穿越也记作collision，不应解释为真实机架碰撞次数。

复现主比较（不训练）：

```sh
cd /home/yang/drone
.venv/bin/python -m tools.eval_hardware \
  --cfg cfg/tuned.json artifacts/hardware-sim-20261112/mass-only.json cfg/hardware-109g.json \
  --n 2048 --out artifacts/hardware-sim-repeat
```

新增方形轮廓通过128组任意3D旋转与显式8顶点投影对照、15 mm侧向接触边界和历史四桨盘回归验证；`tools.costcheck`与`tools.costorder`验证成功代价低于碰撞、碰撞低于超时。下一步应在硬件配置上适配物理推力到RC的转换并重新训练/验证策略，旧97%仿真成绩不能沿用。

## 109 g训练候选与机载特征限制（2026-11-12）

已完成两阶段BC→DAgger训练，均保持42维、两层192宽度tanh结构和物理推力/角速度动作契约。第一阶段种子0从原机载模型初始化，使用`hardware-109g.json`；第二阶段种子11从第一阶段最佳模型初始化，使用独立`hardware-109g-features.json`。每阶段都是新的标签任务，重新采集专家和学生数据；每阶段第0轮BC加12轮DAgger、每轮3000次更新、基础1024环境、近距倍率3:1:1:1、近门采样权重4，最多800万条聚合数据。具体命令见[训练说明](training.md#109-g硬件迁移)。

第二阶段将`cam.quad_features=false`、`task.thrust_feature=false`，学生输入11–14和41固定为0，匹配当前机载`quad_ok=0`、`k_hat=1`的信息可用性。几何专家仍利用真值和内部推力估计提供特权标签，不将这些状态泄漏给学生。回归确认此开关只改变指定观测，不改变动力学、噪声采样及其余输入。

选模仅用seed1234、n512、fresh start和完整360步；两个阶段均选中round11，不能将最终round12的`last.pt`误当最佳。下表为冻结模型后的TEST_SEED98765、n2048、fresh start、起点1.5–15 m、完整360步约12 s结果，域随机化与延迟抖动保留：

| 模型及输入 | 配置 | 成功率 |
|---|---|---:|
| 原机载模型，当前特征限制 | hardware-109g-features.json | 0/2048 |
| 第一阶段，完整仿真特征 | hardware-109g.json | 94.73%（1940/2048） |
| 第一阶段，当前特征限制 | hardware-109g-features.json | 7.28%（149/2048） |
| 第二阶段，当前特征限制 | hardware-109g-features.json | 60.99%（1249/2048） |

| 起点距离 | 第一阶段/完整特征 | 第二阶段/当前特征限制 |
|---|---:|---:|
| 1.5–3 m | 87.01% | 52.54% |
| 3–6 m | 96.48% | 61.82% |
| 6–11 m | 96.09% | 62.50% |
| 11–15 m | 95.61% | 64.16% |

分段每组n1024、seed98772、完整360步。第二阶段在主测试中39.01%碰撞、0超时，成功穿越平均最小边缘余量5.61 mm；碰撞仍沿用原仿真“负余量穿过门平面”的定义，不是实机碰撞次数。另以测试种子98766、98767各2048次得到63.48%、62.74%；同一模型的三个测试种子均值62.40%，样本标准差1.28个百分点。这是评估随机性检查，**不是三次独立训练的复现**。

两个候选包分别为`runs/hw109_20261112_s0/candidate/`和`runs/hw109_features_20261112_s11/candidate/`，包含`policy.pt`、`policy.h`、`golden.txt`、配置和带哈希清单；现有实际C运行时对256组新样本的最大输出误差分别1.252e-6、1.073e-6，均通过1e-5阈值。已保存每轮checkpoint、聚合dataset及配置/源码/初始化哈希，当前板端权重和服务未替换。

本次还修正了专家数据采集：变长批量中的已终止episode继续积分时，其后续状态不再进入训练集。数据集恢复检查有效参数，拒绝以同名配置文件混用旧质量标签；兼容字段可按默认值补齐。数据采样、缺失特征隔离、恢复配置拒绝、`costcheck`和`costorder`均通过。

完整结果、源码快照和图见`artifacts/hw109-training-20261112/report.md`、`summary.json`、`training-and-test.png`。60.99%更接近当前特征条件，不能用94.73%描述现有机载链路。该配置仍未模拟完整RAW灯条误差，最大推力2.8 N、厚度20 mm、内参与相机偏移、阻力及总延迟仍含未测假设；真实牛顿→RC油门和rates/expo转换尚未完成，仿真成绩不能称为自主飞行验收。

## 黑匣子局部推力模型（2026-11-13）

新增`cfg/hardware-109g-log-thrust.json`，保持109 g特征受限观测，加入电压补偿的局部接收机油门曲线。`tools/fit_thrust.py`直接使用`rcData[3]`拟合，而不是将四电机命令当作接收机油门。设`u=(rcData[3]-1000)/1000`，第一段464个温和近水平样本得到：

```
T_proxy_N = (V/3.5)^2 * (0.7990019411*u + 1.6451533972*u*u)
```

支持范围RC1588–1776 μs、3.04–3.41 V。第二段670点验证原二次式RMSE0.071814 N（代理均值6.405%）；其中612点处于第一段矩形覆盖范围，RMSE0.065950 N。实际采用局部二次式、两端线性延拓的转换，在全部670点上RMSE0.075777 N。推力代理仍为109 g乘IMU机体z比力，没有再次加重力；这不是推力台测量。

模拟对象使用两段联合拟合`c1=1.0772932693,c2=1.2701736679`，控制转换器使用第一段的逆映射，两者不同，避免正逆抵消。联合拟合使用了两段数据，不能再称第二段为联合模型的独立验证。仅局部二次式来自日志；低端线性接(0,0)、高端线性接3.5 V时2.8 N，均未实测。电压每回合在3.04–3.41 V均匀取样且固定，不模拟550 mAh电池放电；V²规律和原±10%推力增益随机化是保留的模型假设。

策略仍输出牛顿与机体角速度，执行器内部先将期望推力变成RC，再用对象曲线得到实际目标推力，随后沿用原一阶滞后。没有把PWM二次式直接套在牛顿动作上，也没有把滤波gyro的有效响应时间当作电机tau。3.2 V名义悬停逆映射约1671.8 μs；当前板端线性转换仅约1381.9 μs。候选须连同电压补偿与饱和后的牛顿动作历史一起使用，单换权重不能实现这份配置。

拟合、源码快照、训练过程、留出结果和C转换验证统一保存于`artifacts/log-thrust-training-20261113/`。训练与评估使用同一新对象比较，不能直接沿用旧对象上的60.99%作提升基准。ANGLE温和飞行向rates模式迁移仍属近似，最大推力、厚度、RAW相机、rates/expo及总延迟等缺口保留。

已完成三个同预训练初始化、不同数据/训练种子23/24/25的迁移任务，每组13次拟合，保留新对象聚合dataset后恢复到round12。按SEL_SEED1234/n512选择的最佳轮次分别10/9/12，再按验证集选择seed25候选；没有使用测试集选模。冻结后TEST_SEED98765、每模型n2048、fresh start、完整360步、同一日志对象并启用电压补偿得到：

| 模型 | 新日志对象留出成功率 |
|---|---:|
| 上一版109 g受限特征策略 | 59.62%（1221/2048） |
| 日志适配seed23/round10 | 65.23%（1336/2048） |
| 日志适配seed24/round9 | 64.55%（1322/2048） |
| 日志适配seed25/round12，验证集选中 | 65.92%（1350/2048） |

三个迁移种子均值65.23%、样本标准差0.68个百分点；选中候选比同条件旧策略高6.30个百分点，不是真机成功率。选中模型近/中/远距离分段56.05/64.65/68.07/66.50%（每段n1024、seed98772）。终止前80.07%的命令在局部RC覆盖内，其余约20%仍依赖未实测延拓。只关闭牛顿→RC补偿、原样沿用板端线性转换时，旧109 g候选和新选中候选在同一对象均0/2048，说明单换权重不成立。

三组`candidate/`均已导出，实际C策略256组检查最大误差1.386e-6/1.296e-6/1.490e-6，推力转换4096点最大误差0.0002491 μs。选中包为`runs/hw109_logthrust_20261113_s25/candidate/`。禁用新对象重跑原109 g受限配置，精确复现旧1249/2048；板端文件未替换。完整报告`artifacts/log-thrust-training-20261113/report.md`。

</details>
