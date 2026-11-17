# 非对称PPO

来源分支`codex/asymmetric-ppo-research`，与主分支时序DAgger组成两种纯策略网络方案。动作网络使用部署可用142维时序输入、2×192 tanh MLP；训练价值网络读取特权真值，评估仅使用动作网络。采用pre-tanh高斯似然、done屏蔽GAE、KL早停及初始化策略锚定。

`best/`仅保留原SEL1234/n512选定seed61/iter50的`policy.pt`、完整160次训练曲线、配置、训练清单、选择身份和正式对照证据。权重SHA256为`986a39e4bf8e04c8e0b936e90f9ddf3207058957bd6aebf89647db7e864bc75e`。验证成功率51.76%；测试98765/98766/98767各2048回合、fresh start、完整840步，2902/6144（47.23%）。s56基线2903/6144（47.25%），没有实质改进。

seed62测试2913/6144的对照数值保留在原报告，其训练产物已归档，不能按测试改选。`best/results/`保留原冻结文件和报告，不修改历史路径和哈希；当前可执行路径见`best/selection.json`。

```sh
.venv/bin/python -m strategies.asymmetric_ppo.test
.venv/bin/python -m strategies.asymmetric_ppo.evaluate --out work/ppo-eval-new
# 两训练种子顺序重跑，不覆盖best
strategies/asymmetric_ppo/run.sh work/ppo-new
.venv/bin/python -m strategies.asymmetric_ppo.evaluate --run work/ppo-new/seed61 --out work/ppo-new-eval
```

初始化读取视觉惯性目录中同一个s56回退网络，共享`train/temporal_policy.py`、`train/evaluation.py`和`sim/`。保留目录不含优化器/采样器状态，不能用于精确续训；旧完整状态可从项目外归档取回，新实验用自身last.pt加`--resume`。
