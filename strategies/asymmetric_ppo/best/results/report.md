# 非对称 PPO 研究结果

配置 `cfg/hardware-current.json`；110 g、14°相机、140×140 mm净开口及110 mm保守外廓。
固定测试种子98765/98766/98767，各2048回合，fresh start，完整840步/12秒。
仅用SEL1234/n512选择迭代和训练种子，测试前冻结哈希。两个训练种子共享s56初始化。

| 模型 | 验证选择 | 成功数/6144 | 成功率 | 对s56变化 |
|---|---:|---:|---:|---:|
| Ray DAgger s56 | round7 | 2903/6144 | 47.25% | — |
| PPO s61 | iter50 (51.76%) | 2902/6144 | 47.23% | -0.02个百分点 |
| PPO s62 | iter150 (50.78%) | 2913/6144 | 47.41% | +0.16个百分点 |

验证阶段是否超过初始模型：True。
验证选择的PPO种子为61；测试相对基线变化-0.02个百分点。

动作网络仍是142维、2×192 MLP，训练真值只供价值网络；评价和C导出均不加载价值网络。
PPO使用pre-tanh高斯似然、done屏蔽GAE、KL早停及初始策略锚定。
训练奖励保留现有稠密代价，将平滑碰撞终止项换为真实布尔终止惩罚并加成功奖励。
本次实验仅在仿真运行，尚未安装板端。原s55受保护台架和相机bench保护保持。

方法来源：

- https://arxiv.org/abs/1710.06542 — Asymmetric Actor Critic for Image-Based Robot Learning
- https://arxiv.org/abs/1707.06347 — Proximal Policy Optimization Algorithms
