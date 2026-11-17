# 时序 DAgger（主分支）

这是主分支当前部署的策略，训练种子55、round5，身份`hw110_14deg_lamp56_temporal_s55_r5`。`best/`仅保留这一次训练的checkpoint、配置、轮次指标、训练清单、C导出及正式留出证据。checkpoint SHA256为`b9fcdfcc35d3471329c2dd3e851263892220cffe058c376df36b7e3446285794`。

round5按SEL1234/n512选中，验证成功率44.14%。固定测试种子98765/98766/98767，各2048回合、fresh start、完整840步，成功2530/6144（41.18%，测试种子样本标准差0.88个百分点）。这是仿真指标，不是飞行成功率。

网络使用42维原始观测、因果多尺度历史、两层192宽tanh网络。s55由s54初始化，在修正灯条几何上重新采集射线教师标签，采用初始水平射线教师、近门1.5 m样本权重8和等价重估固定归一化。共享训练入口为`train.temporal_dagger`，共享观测/网络/仿真实现位于`train/`与`sim/`。原始dataset随旧训练树保存在项目外归档；本best记录不含精确续训所需的dataset和优化器状态。

```sh
.venv/bin/python -m strategies.temporal_dagger.train --cfg cfg/hardware-current.json --init strategies/temporal_dagger/best/policy.pt --out work/temporal-dagger-new --seed 56 --rounds 8 --iters 2000 --envs 256 --teacher-heading ray --near-weight 8 --renormalize
.venv/bin/python -m tools.diagnose_current_policy --checkpoint strategies/temporal_dagger/best/policy.pt --out work/temporal-dagger-diagnosis.json
```

三个目录分别代表三个控制方案。主分支DAgger和PPO共享时序网络表示；PPO使用独立的策略梯度更新。视觉惯性方案在s56网络上添加状态估计和几何控制。
