# Drone：视觉引导无人机

项目包含仿真训练和 RV1103 机载运行两部分。训练使用 BC → DAgger；当前机载为110 g／14°上仰相机时序s55候选，42维原始观测编码为142维，网络宽度192。

当前已完成 Luckfox Pico Mini（RV1103）与 iNAV 10.0.0 的台架部署：识别黑板和两侧紫白灯条、策略推理、MSP 输出、AUX4 接管配置、开机自启与故障恢复。默认640×480 RAW10／约70 FPS，策略约69 Hz、RC确认约69 Hz。**飞行适配尚未完成**，具体缺口见[部署说明](onboard/README.md)。

当前统一配置为[`cfg/hardware-current.json`](cfg/hardware-current.json)：110 g、相机上仰14°、光心前25/上20 mm、45 mm桨、65 mm厚度，以及已接受的RAW640内参/畸变。穿越门洞140×140 mm、识别板135×125 mm、测距灯条56 mm分别建模；70 Hz、840步/12秒，保留33.3 ms物理历史。重新采集标签训练的s55/round5已替换本地和板端权重；同条件三测试种子穿框成功率41.18%（2530/6144），冻结s54为35.86%、s44为39.96%。旧12°配置以及第一版面积测距成绩保留为历史结果。详见[当前参数](cfg/README.md)及[硬件记录](docs/hardware-calibration.md)。策略身份、选模、评估与哈希入口为[`cfg/current-policy.json`](cfg/current-policy.json)。当前是受保护台架版本，仍不足以作为自主穿框验收。

2026-11-15新增本地候选[`hw110_14deg_ray_temporal_s56_r7`](cfg/next-policy.json)：同一活动配置及三测试种子、各2048回合、fresh start、完整840步下成功2903/6144（47.25%），相对已部署s55的41.18%提升6.07个百分点；另一训练种子为45.54%。改动集中在接近轨迹教师、近门权重和输入归一化，仍使用原142维时序输入。候选C/ARM检查通过，尚未安装板端；当前台架仍运行s55。完整[对照报告](artifacts/policy-improvement-20261115/held-out/report.md)及[训练方法](docs/training.md#接近轨迹教师与近门训练)已保存。

## 常用操作

在 WSL 项目目录执行：

```sh
cd /home/yang/drone

# 查看板端状态
python3 tools/board_ssh.py /oem/drone/status_policy.sh

# 打开识别预览：Windows 浏览器使用启动后打印的 Preview (Windows / WSL) 地址
python3 tools/live_preview.py --port 8765 --every 4

# 本机编译与回归检查（当前110 g／14°策略）
make -C onboard all test
python3 tools/test_rotated_geometry.py
.venv/bin/python -m tools.test_hardware_geometry
.venv/bin/python -m tools.test_camera_cadence

# 测量当前板端负载，结果在 artifacts/（忽略）
python3 tools/benchmark_board.py --seconds 60

# ARM 交叉编译，产物位于 onboard/build/arm/
make -C onboard arm

# 更新最新仿真成果网页；读取已保存评估，不重跑模拟
.venv/bin/python -m tools.build_report
.venv/bin/python -m tools.replay --out runs/replay.json
.venv/bin/python -m tools.check_replay
.venv/bin/python -m tools.build_replay
# 浏览 http://127.0.0.1:8877/runs/report.html
.venv/bin/python -m http.server 8877 --bind 127.0.0.1
```

Windows 浏览器优先打开预览启动后打印的 `Preview (Windows / WSL)` 地址；WSL 内可用 `http://127.0.0.1:8765/`。WSL 的 localhost 转发失效时，Windows 访问这个回环地址会失败，排查步骤见[预览说明](docs/vision.md#预览)。

预览暂时停止策略服务，Ctrl+C 退出后恢复。AUX4 高档（1800≤PWM<2100）接管且退出 ANGLE，低/中档为 ANGLE。用户已报告拆桨轴向、模式与失联检查完成；自主飞行和空中交接仍未验收。

## 目录

```text
drone/
├── onboard/       机载 C 程序、策略权重、启动脚本和回归样本
│   ├── fixtures/  golden 数据与真实相机回归帧
│   └── build/     编译产物（忽略，不纳入版本管理）
├── sim/           动力学、相机、观测、专家与代价函数
├── train/         BC、DAgger 和 BPTT 诊断入口
├── tools/         预览、板端 SSH、训练启动、评估及研究诊断
├── cfg/           当前硬件用 hardware-current.json；历史实验显式用原配置
├── docs/          训练、策略设计、视觉、标定与研究结论
├── refer/         论文、文本及 RV1103 硬件资料
├── figs/          设计插图
├── runs/          实验结果与模型；未参与本轮清理
└── .toolchains/   本机交叉编译器（忽略）
```

## 文档入口

| 内容 | 文档 |
|---|---|
| 部署、模式、状态、保护及已知限制 | [onboard/README.md](onboard/README.md) |
| 目标尺寸、灯条检测、旋转框和预览接口 | [docs/vision.md](docs/vision.md) |
| 训练、恢复、评估与可视化 | [docs/training.md](docs/training.md) |
| 42 维观测、动作契约与控制结构 | [docs/policy-design.md](docs/policy-design.md) |
| 待测硬件参数 | [docs/hardware-calibration.md](docs/hardware-calibration.md) |
| 已验证的研究结论与实验陷阱 | [docs/research-notes.md](docs/research-notes.md) |
| 工具分类 | [tools/README.md](tools/README.md) |
| 协作约定与当前事实 | [AGENTS.md](AGENTS.md) |

训练依赖放在 `.venv/`；预览需要 Python、Paramiko、NumPy 和 Pillow。`onboard/policy.h` 是当前部署权重，`onboard/fixtures/golden_hw110_14deg.txt`是对应数值基准；旧s44基准保留；旧`golden.txt`保留供历史复现。编译 ARM 时可通过 `ARM_CC` 覆盖工具链路径。
