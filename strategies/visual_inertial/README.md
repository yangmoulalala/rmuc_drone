# 视觉惯性控制

来源分支 `codex/visual-inertial-control`。研究目录索引见[仓库首页](../../README.md)。

`controller.py`实现误差状态EKF及27个初始门姿态假设；`evaluate.py`将传感器合成与控制器分开。有效灯条观测至少20帧、进入2 m后启用，以1.25 m/s规划穿越。网络回退固定ray DAgger seed56/round7。

主体是控制器，不是额外训练的网络。`best/policy.pt`是唯一回退网络，SHA256 `0563332ea5a582e419c8a53927b8ba3af1544768a0366aa44eaef28ea21b178a`；保留其训练曲线、配置、训练清单和C导出/基准。网络自身成功2903/6144（47.25%）。

固定控制器在测试98765–98770各2048回合，当前硬件配置、fresh start、完整840步/12秒下，合计11174/12288（90.93%）。`best/results/`保留该候选逐回合正式/确认结果、汇总和无导航对照；多个测试种子不算额外训练记录。

导航速度每4个70 Hz步更新，假设噪声0.05 m/s、偏置±0.02 m/s；比力由仿真速度差分合成。MTF02精度/偏置/频率未独立测量，机载MSP尚未接入该速度；控制器未部署、未实飞。无导航对照83.30%说明90.93%依赖传感器假设。

```sh
.venv/bin/python -m strategies.visual_inertial.test
.venv/bin/python -m strategies.visual_inertial.evaluate --n 2048 --seeds 98765 98766 98767 98768 98769 98770 --out work/vi-eval-new.json
.venv/bin/python -m strategies.visual_inertial.evaluate --no-nav-velocity --n 512 --seeds 1234 2468 --out work/vi-no-nav-new.json
```

当前身份入口`cfg/visual-inertial-candidate.json`，原清单为`best/results/candidate.original.json`。迁移记录区分原评估哈希和当前导入/CLI布局；控制器、物理仿真、回退权重字节保持。s56选模证据见`best/results/fallback-frozen-selection.original.json`。
