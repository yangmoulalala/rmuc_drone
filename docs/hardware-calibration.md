# 当前硬件与标定

用户已于2026-11-14接受RAW640标定，并于11月16日确认退出行为、授权该模型用于s55输出。不要重复要求原棋盘采集、退出确认或授权。模型保留bench来源，独立批准绑定模式、尺寸、内参SHA与策略ID；缺失/不符继续保护，禁止改标志绕过保护。

活动配置`cfg/hardware-current.json`：110 g、90 mm轴距、45 mm桨、65 mm厚度、110 mm保守碰撞方盒；相机14°上仰、光心前25/左0/上20 mm，RAW640约70 FPS。最大推力2.8 N、55±8 ms延迟、阻力/执行器响应仍有估计成分。门洞140×140 mm、识别板135×125 mm、灯条56 mm分别建模。棋盘内参不包含安装pitch；飞控`align_board_pitch=-5`不能改成14代替相机角度。

RAW内参约fx819.7184/fy823.4611/cx289.0905/cy237.5085，Brown–Conrady k3=0，中心水平视场约42.65°。完整数值以配置和模型为准。策略uv使用虚拟系数0.8540813798/0.4804207761；光心位移在投影仅应用一次。

已接受模型`artifacts/hardware-calibration/bench-model-20261114/camera_model_raw10_640x480`，SHA256 `b09eeddaaffbbccbe8d026d885058040d95ed172028ad8206f130a7b78b996f1`。棋盘32/50/100 cm中位数误差−4.855%/−0.992%/−4.153%；32 cm曾误标30 cm，更正记录保留。灯条50/100 cm中位数−0.6004%/+1.3028%，100 cm有1/16帧超5%。不能称每帧精度均通过。原始51张棋盘、测距记录和`range-summary.md`保留在标定树。

2026-11-16 22:17确认RAW及Viewer rotation0正向，当前传感器roll0，已撤销错误180°策略取反。方向/部署身份见`cfg/current-policy.json`及`artifacts/s55-policy-direction-20261116/`。

只有用户要求新标定或硬件/模式改变时才建立新目录，不覆盖已有模型/证据。当前工具支持9×7棋盘；暗RAW在检测副本拉伸亮度，求解仍使用原图坐标。测距统一从光心到目标中心斜距。

```sh
python3 tools/live_preview.py --port 8765 --every 8
.venv/bin/python tools/calibrate_camera.py --help
.venv/bin/python tools/check_camera_range.py --help
.venv/bin/python tools/prepare_camera_bench.py --help
.venv/bin/python -m tools.test_hardware_geometry
.venv/bin/python -m tools.test_camera_calibration
.venv/bin/python -m tools.test_camera_range
```

禁止在线卸载/重载相机驱动（曾有CIF Oops）。常驻策略期间不要另开video0查询格式，从状态文件读尺寸。旧四参数安装流程已退役，维护入口为`tools/deploy_onboard.py`和[机载说明](../onboard/README.md)。

局部推力代理仅有RC1588–1776 μs、3.04–3.41 V日志支持，高低端延拓、最大推力和真实内环响应未完整测量。MTF02导航速度现有RV1103本地接收/水平保持候选，但流速轴向与控制响应尚未独立标定或上板验证。视觉惯性仿真所用速度/比力假设仍未机载验证。

新100 Hz反馈/70 Hz控制候选要求新固件协议v2及60 ms新鲜度保护，尚未部署/刷入，见`artifacts/feedback-100hz-control-70hz-20261117/report.md`。旧109 g/12°训练及标定长篇历史已项目外归档，当前原始标定/飞行证据仍保留。
