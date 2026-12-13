# 训练与评估

研究记录按目录保存，见[时序 DAgger](../strategies/temporal_dagger/README.md)和[视觉惯性](../strategies/visual_inertial/README.md)。[非对称 PPO](../strategies/asymmetric_ppo/README.md) 已于 2026-12-13 停止维护，其代码与冻结记录仅供历史核对。

共享`train/policy.py`是基础MLP，`temporal_policy.py`是142维因果编码，`temporal_dagger.py`负责时序标签采集/训练，`dagger.py`仅保留被使用的数据采集/加权拟合，`evaluation.py`提供统一fresh-start/full-horizon评估。旧BC/BPTT训练CLI已归档。

新s56配方实验以当前s55初始化：

```sh
.venv/bin/python -m strategies.temporal_dagger.train --cfg cfg/hardware-current.json --init strategies/temporal_dagger/best/policy.pt --out work/ray-dagger-new --seed 56 --rounds 8 --iters 2000 --envs 256 --teacher-heading ray --near-weight 8 --renormalize
```

恢复新实验必须保留该run的dataset.pt、last.pt、best.pt和配方并使用`--resume`。保留的best目录只有推理checkpoint与身份，不能冒充精确续训。旧完整训练状态在项目外归档。

活动配置110 g/14°/640×480，1/70 s控制、1/30 s历史、完整840步。学生不读取真实法向、世界位置或推力效率；s56使用初始水平射线教师、近门1.5 m样本权重8及等价重估固定归一化。

只用SEL1234/n512选模并在测试前冻结，TEST98765起固定种子用于报告。不得按测试选训练种子/轮次。性能结论注明cfg、种子、n、reset和horizon；多个测试种子不是独立训练复现。新训练及报告写work，不覆盖best。

```sh
.venv/bin/python -m tools.eval_hardware --cfg cfg/hardware-current.json --n 2048 --seeds 98765 98766 98767 --bands none --out work/policy-eval-new
.venv/bin/python -m tools.costcheck
.venv/bin/python -m tools.costorder
tools/test_simulation.sh
```
