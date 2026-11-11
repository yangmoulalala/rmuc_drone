# 05 复核修复记录（2026-11-10）

> 本文件取代 `CRITICAL_FIXES.md` / `FIXES_SUMMARY.md` 中"修复完成"的结论。
> 修改前的文件备份为 `*.bak_review`。

## 0. 为什么之前的训练一直不成功

用 `tools/costbreak.py`（按结局拆分每一项代价）实测，旧代价函数下**撞门比成功便宜**：

| 起点 | 专家慢速成功 | 已训练策略高速撞门 |
|---|---|---|
| 11–15 m | 120.6（其中 `center`=59.6, `tgo`=33.5） | 远距撞门 ~ 40 罚 + 少量密集代价 |

`center` 项用固定 0.2 m 尺度，13 m 处 5 m 横偏每步代价 ~25，"慢慢飞过去"累积的密集代价
超过了一次性碰撞罚。再叠加下面的三个 bug，BPTT 是**正确地**学会了"高速冲过去"。

## 1. 修复列表

| # | 问题 | 位置 | 修复 |
|---|---|---|---|
| 1 | `c["cross"]` 在求和之后才赋值，从未进入损失 | `sim/env.py` step | 所有项统一在最后求和（速率项 ×dt，一次性项 `cross/term/prog` 直接加）；`test_fixes.sh` 断言 `cost == Σcost_terms` |
| 1b | `cross` 无上限，远离门框穿面时 ~10⁴，梯度淹没一切 | 同上 | 截断到 `short_cap+1` |
| 2 | `o_dot_obs`（含 σ_v 噪声）算了没用 | `sim/env.py` _obs | 观测改用 `o_dot_obs`；测试断言 σ_v 改变观测 |
| 3+4 | "分段 BPTT" 每次 reset，只训前 0.67 s；`horizon=seg` 使远距起点全部超时 | `train/bptt.py` | **真正的截断 BPTT**：episode 跨迭代连续，每 `--seg` 步 detach 一次，结束的 env 单独 `reset_where`；超时按每个 env 的完整 horizon 计 |
| 5a | `n_b` 门法向零噪声、15 m 处也有效 | `sim/camera.py` | 需表观宽度 ≥ `min_quad_px`（处理像素）才给 quad；法向噪声 `n_noise_deg`，随 1/像素宽放大 |
| 5b | 像素噪声按 2560 传感器像素，实际处理分辨率 1280 | `sim/camera.py` | 新增 `cam.proc_width`，所有像素阈值/噪声按处理像素定义 |
| 5c | 只有 1 帧（33 ms）延迟，`delay_s` 未用 | `sim/quad.py`, `sim/env.py` | 总延迟 `delay_s=55 ms ± 8 ms`：1 个 ZOH 步 + 步内分数延迟 |
| 5d | 无域随机化 | 同上 | 每 episode 随机质量 ±10%、推力增益 ±10%、阻力 ±20%、执行器时间常数 ±20%（`task.dr*`） |
| 6 | 无传统基线 | `sim/expert.py` | 特权几何控制器独立成模块；每次训练开始在测试种子上评估并打印（**特权**：读真值，非可部署） |
| 7 | 训练 `succ` 来自 20 步分段，与评估不可比 | `train/bptt.py` | 训练日志统计窗口内**真实结束的 episode**，另报 `succ_fresh`（只统计远距新起点） |
| 8 | 选模型与报告用同一种子 | 同上 | 选模型 seed 1234，训练结束后在 seed 98765 上测试并写入 `best.pt["eval_test"]`（含分距离段） |
| 9 | 观测未归一化 | 同上 | 首次训练用专家轨迹拟合 `obs_mean/std`（std 下限 0.05） |
| 10 | 运行中改写 `params.task.ir_d_max` | 同上 | 删除；`reset(ir_d_max=...)` 改为参数 |
| — | `center` 项远距尺度过小导致"撞比飞便宜" | `sim/env.py` | 尺度 `l_pred + center_k·d`（远距为角度误差，近处仍为 0.2 m） |
| — | preflight 纵向余量算法与 env 不一致 | `sim/preflight_check.py` | 统一为 `H/2 - t/2` |
| — | 专家控制器两份拷贝 | `tools/costcheck.py` | 委托给 `sim/expert.py` |

**未改**：#11 碰撞判定把门当成无限大的墙（门框外穿面也算撞门）。对 5–15 m、±22° 漏斗任务影响很小，暂保留。

## 2. 新发现：域随机化后特权专家也只有 ~80%

| 配置 | 专家成功率（seed 98765, n=512） |
|---|---|
| 无 DR，延迟 33 ms | 100% |
| 无 DR，延迟 55 ms | 100% |
| **有 DR**，延迟 33 ms | 82% |
| **有 DR**，延迟 55 ms | 80% |

→ 延迟不是问题，**推力/质量失配**才是：专家按标称质量算推力，±10% 失配导致高度偏差
（竖直余量 ±60 mm）。说明：
1. 真机上 M0 的**推力曲线标定是成败项**，比延迟测量更重要；
2. 策略必须从观测中隐式辨识推力（`a_hist` + `o_dot`）。80% 是"不估计推力"的上界，
   学习策略有机会超过它。

## 3. 验证

```bash
bash test_fixes.sh      # 行为级回归测试（不是只查维度）
python tools/costbreak.py --cfg cfg/tuned.json             # 专家各结局代价
python tools/costbreak.py --cfg cfg/tuned.json --ckpt runs/x/best.pt
python train/bptt.py --envs 256 --iters 400 --cfg cfg/tuned.json --out runs/x --seed 0
```

`--segmented` 仍可传但会被忽略（训练总是截断 BPTT）。旧 checkpoint 的 `eval` 字段
在旧仿真下得出，与新数字不可比。

## 4. 训练加速（实测，RTX 4060 Ti）

瓶颈是 **kernel 下发（launch-bound）**，不是算力：

| envs | 每步 fwd+bwd |
|---|---|
| 256 | 39.5 ms |
| 4096 | 37.9 ms |
| 16384 | 34.5 ms（显存 1.7 GB） |

| 措施 | 每步（4096 envs） | 梯度一致性 |
|---|---|---|
| eager | 41.0 ms | — |
| **compile `quad_step`**（已启用） | **24.6 ms** | cos 0.99999994 |
| + compile `observe` | 47.1 ms（更慢） | — |
| compile 整个 `env.step` | 39.6 ms，并因 `self.k`/`o_prev is None` 反复重编译 | — |

- 默认 `--envs 4096`（同耗时 16 倍样本）、`quad_step` 用 `torch.compile`（`--no-compile` 关闭）。
- 综合：每个样本的耗时约为原来的 1/27。
- 与旧的 256-env 结果、`seedspread` 数字**不可直接比较**（梯度噪声不同）；学习率 5e-4、clip 1.0 未对大 batch 重调。
- CUDA Graph 暂不做：`reset_where` 依赖 `done.any()`，需先把部分 reset 改成无分支的 `torch.where` 全量路径；收益上限是剩下的约 25 ms 中的下发开销，留待观测确认后再做。
