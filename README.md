# Drone：视觉引导无人机

项目包含仿真训练和 RV1103 机载运行两部分。训练使用 BC → DAgger；当前机载为109 g时序s44候选，42维原始观测编码为142维，网络宽度192。

当前已完成 Luckfox Pico Mini（RV1103）与 iNAV 10.0.0 的台架部署：识别黑板和两侧紫白灯条、策略推理、MSP 输出、AUX4 接管配置、开机自启与故障恢复。默认640×480 RAW10／约70 FPS，策略约69 Hz、RC确认约69 Hz。**飞行适配尚未完成**，具体缺口见[部署说明](onboard/README.md)。

相机同步仿真使用`cfg/hardware-109g-raw640-70fps.json`，70 Hz、840步/12秒，并保留机载33.3 ms物理历史。冻结时序s44在推力补偿条件下成功率73.93%（4542/6144），部署前旧权重＋线性RC对照0/6144；均为仿真。s44、实时电压补偿和iNAV非线性RC反算已于2026-11-13接入并台架部署，检测器保持不变，内参/电池/FAILSAFE等保护仍有效。结果与限制见[硬件评估](docs/hardware-calibration.md)，当前接入见[部署说明](onboard/README.md)。

## 常用操作

在 WSL 项目目录执行：

```sh
cd /home/yang/drone

# 查看板端状态
python3 tools/board_ssh.py /oem/drone/status_policy.sh

# 打开识别预览：http://127.0.0.1:8765/
python3 tools/live_preview.py --port 8765 --every 4

# 本机编译与回归检查
make -C onboard all test
python3 tools/test_rotated_geometry.py

# 测量当前板端负载，结果在 artifacts/（忽略）
python3 tools/benchmark_board.py --seconds 60

# ARM 交叉编译，产物位于 onboard/build/arm/
make -C onboard arm

# 更新最新仿真成果网页；读取已保存评估，不重跑模拟
.venv/bin/python -m tools.build_report
# 浏览 http://127.0.0.1:8877/runs/report.html
.venv/bin/python -m http.server 8877 --bind 127.0.0.1
```

预览暂时停止策略服务，Ctrl+C 退出后恢复。AUX4 高档（1800≤PWM<2100）接管且退出 ANGLE，低/中档为 ANGLE。实际遥控器切换尚未验收。

## 目录

```text
drone/
├── onboard/       机载 C 程序、策略权重、启动脚本和回归样本
│   ├── fixtures/  golden 数据与真实相机回归帧
│   └── build/     编译产物（忽略，不纳入版本管理）
├── sim/           动力学、相机、观测、专家与代价函数
├── train/         BC、DAgger 和 BPTT 诊断入口
├── tools/         预览、板端 SSH、训练启动、评估及研究诊断
├── cfg/           仿真配置；正式实验显式使用 tuned.json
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

训练依赖放在 `.venv/`；预览需要 Python、Paramiko、NumPy 和 Pillow。`onboard/policy.h` 是当前部署权重，`onboard/fixtures/golden_temporal_s44.txt`是对应数值基准；旧`golden.txt`保留供历史复现。编译 ARM 时可通过 `ARM_CC` 覆盖工具链路径。
