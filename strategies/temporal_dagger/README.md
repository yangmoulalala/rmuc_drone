# 时序 DAgger（主分支）

主分支当前已升级为**连续撞击（`continuous_impact`）**时序 DAgger 策略，最新训练与导出身份为 `hw110_14deg_lamp56_temporal_s55_cont_r7`（种子 55、round7，基于 `cfg/hardware-current.json` 当前 800×424 标定内参训练），C 权重已安装至 `onboard/policy.h`（同步 `onboard/hardware_config.h` 与 `cfg/current-policy.json`），checkpoint 与导出包位于 `work/s55-continuous-impact/`。

- 连续撞击仿真验证（SEL1234/n512，1.5–15.0 m，12 s）：单次命中率 `hit1=97.07%`、连续撞击率 `hit2=90.63%`、`hit3=74.41%`、场均有效装甲撞击 `3.45` 次、平均命中裕度 `48.0 mm`、平均撞击速度 `1.63 m/s`。
- 留出多测试种子（98765/98766/98767，各 512 回合，1.5–15.0 m，12 s）：平均 `hit1=95.44%`、`hit2=87.96%`、`hit3=70.64%`、场均 `3.26` 次有效撞击；近距 0.8–3.0 m（seed=98765，n=512）`hit1=98.63%`、`hit2=91.80%`、`hit3=89.65%`、场均 `4.87` 次有效撞击。C 运行时 256 组 golden 基准最大绝对误差 `1.132e-6`。
- `best/` 按项目约定保留原单次穿越基线 `hw110_14deg_lamp56_temporal_s55_r5`（SHA256 `b9fcdfcc35d3471329c2dd3e851263892220cffe058c376df36b7e3446285794`，测试 2530/6144 = 41.18%）不覆盖。

网络使用 42 维原始观测、因果多尺度历史（142 维）、两层 192 宽 tanh 网络。连续撞击模式在 `sim/env.py` 中引入 0.36 弹性墙面反弹与撞击角速度扰动，使用 `train/approach_teacher.py` 中的 `ContinuousImpactTeacher`（撞击→受限仰角回退并下沉 0.14 m 保持 14° 上仰相机视场锁定→拉距至 0.90 m 再次冲锋）采集教师标签，共享训练入口为 `train.temporal_dagger`。

```sh
PYTHONPATH=. .venv/bin/python -m strategies.temporal_dagger.train --cfg cfg/hardware-current.json --init strategies/temporal_dagger/best/policy.pt --out work/s55-continuous-impact --seed 55 --rounds 8 --iters 2500 --envs 192 --teacher-heading continuous_impact --objective continuous_impact --near-weight 6 --near-d 1.5 --renormalize
```

三个目录分别代表三个控制方案。主分支 DAgger 和 PPO 共享时序网络表示；PPO 使用独立的策略梯度更新。视觉惯性方案在 s56 网络上添加状态估计和几何控制。
