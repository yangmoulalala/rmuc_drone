# 视觉惯性控制仿真评估（2026-11-15）

## 固定候选

- 几何控制器：误差状态EKF融合灯条四端点视觉、重力/陀螺仪和加速度；27个初始门姿态假设使用预测像素似然选择。达到至少20帧有效灯条观测且估计位置进入2 m范围后启用，稳定后以1.25 m/s规划穿越。
- 场景：`cfg/hardware-current.json`，110 g、相机上仰14°、RAW640内参/畸变、140×140 mm净开口、完整840步，fresh start (`informed_p=0`)。
- 正式种子：98765–98767，各2048回合；确认种子：98768–98770，各2048回合。正式参数在两个批次之间没有变化。

| 种子 | 成功 | 成功率 | 碰撞 | 超时 |
|---:|---:|---:|---:|---:|
| 98765 | 1834/2048 | 89.55% | 7.13% | 3.32% |
| 98766 | 1850/2048 | 90.33% | 6.45% | 3.32% |
| 98767 | 1877/2048 | 91.65% | 6.10% | 2.34% |
| 98768 | 1889/2048 | 92.24% | 5.91% | 1.86% |
| 98769 | 1873/2048 | 91.46% | 5.96% | 2.59% |
| 98770 | 1851/2048 | 90.38% | 6.69% | 2.93% |
| **合计** | **11174/12288** | **90.93%** | — | — |

按每回合独立的Wilson 95%置信区间为90.41%–91.43%；跨种子成功率样本标准差为1.01个百分点。种子98765单独低于90%，所以90%是六种子总体，不是每种子下界保证。

无导航速度对照在种子1234/2468各512回合、同一控制参数和代码下为84.38%/82.23%（合计83.30%）。该差值说明结果高度依赖新增传感器信息，不能直接归因于相机控制器本身。

## 传感器假设与适用范围

实验生成器从仿真真值合成传感器包，而控制器只接收传感器包：灯条端点使用当前仿真投影及1.5 px噪声；比力由仿真速度差分计算，叠加配置噪声0.15 m/s²和每环境固定偏置范围±0.15 m/s²；导航速度每四个70 Hz控制步更新一次（17.5 Hz），标准差假设为0.05 m/s并带±0.02 m/s固定偏置。RAW像素经Brown–Conrady逆变换后用于滤波。

MTF02导航速度的精度、偏置和频率还没有独立测量，机载MSP解析也尚未接入速度数据；控制器本身还没有板端集成。此分数是仿真研究结果，不能作为实机或飞行成功率。相机保护保持bench，`camera_calibrated=0`；本轮未部署、未ARM、未飞行。

## 复现和代码身份

```sh
.venv/bin/python -m tools.research_visual_inertial --n 2048 --speed 1.25 --switch-range 2 --min-seen 20 --nav-velocity --multiple --seeds 98765 98766 98767 --out artifacts/visual-inertial-20261115/final-heldout-rectified-n2048.json
.venv/bin/python -m tools.research_visual_inertial --n 2048 --speed 1.25 --switch-range 2 --min-seen 20 --nav-velocity --multiple --seeds 98768 98769 98770 --out artifacts/visual-inertial-20261115/confirmation-heldout-rectified-n2048.json
.venv/bin/python -m tools.research_visual_inertial --n 512 --speed 1.25 --switch-range 2 --min-seen 20 --multiple --seeds 1234 2468 --out artifacts/visual-inertial-20261115/no-nav-current-n512.json
```

| 输入 | SHA-256 |
|---|---|
| `cfg/hardware-current.json` | `be3e92358a26532999e35a678a1f21c5b7f1ea4aaee484719493d0a44146c8df` |
| `sim/camera.py` | `0dabae752d0f39d168a0284593d636d2b2eda89fbbcde7a8a3ac5791c640e0db` |
| `sim/env.py` | `7cd70455ccb6683ee56125e405e0d766b1e98deec2d97880316a89460e12af45` |
| `sim/quad.py` | `4a547989f5b3ad9073e0a8846ed7d3fcc3d5b3e38e8189887483c9ce4a075e96` |
| `train/temporal_policy.py` | `dcced2fd72fba586fc3532fcdb26d73dda3992f469d867206ad2dd128434aba9` |
| `train/visual_inertial_control.py` | `c71a61baeb6e421e1231f337841aad4b89dbe8f5f232ee2a7d59e5110c348c38` |
| `tools/research_visual_inertial.py` | `c625991b693a7054f33a8caab14fb6919d860b27308b849abe1b7c33a092b253` |
| `tools/test_visual_inertial.py` | `03c708939e27c20c6555c39a5bac0957eceb7ebe724c1d4410bede8809b154b9` |
| fallback checkpoint `runs/hw110_14deg_ray_20261115_s56/best.pt` | `0563332ea5a582e419c8a53927b8ba3af1544768a0366aa44eaef28ea21b178a` |
