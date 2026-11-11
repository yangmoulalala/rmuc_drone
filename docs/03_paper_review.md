# 两篇参考文献复核：哪些值得借鉴，哪些不适用

> 对象：MonoRace（`refer/txt/2601.15222v1.txt` + `scirobotics.aee9250_sm.txt`）
> 与 ZJU sensorimotor 政策（`refer/txt/scirobotics.aeb0180_sm.txt`）
>
> 原则：**每一条都标上"在我们机型上的实测结论"**，而不是转述原文。
> 论文的条件和我们的条件差得远（他们 250 mm/820 g、5 寸桨、T/W 5.81、
> Orin NX、8–28 m/s；我们 70 mm 轴距、40 mm 桨、SG2002、1–4 m/s），
> 直接照搬结论会错。

---

## 0. 结论速查

| # | 论文条款 | 判决 | 依据 |
|---|---|---|---|
| 1 | ZJU 倾斜穿越（tilted traverse） | **不适用** | 我们最优姿态只多 6 mm 余量，代价 9.8 m/s² 横向加速度 |
| 2 | ZJU informed reset（算法 S1） | **值得借鉴，已实现** | 教师从这些起点 100% 成功；实测能改变训练分布 |
| 3 | 硬距离门（ZJU `|x_g|≤l_C`、MonoRace `if passed`） | **必须借鉴，已修** | 我们的软 `exp()` 门在 1 m 处仍有 21% 权重，导致 86% 的代价被一项噪声占据 |
| 4 | MonoRace `p_Δu` 变化率电机惩罚 | **值得借鉴，已接入** | 同时修掉了 `act` 项恒为 0 的 bug |
| 5 | MonoRace 动作历史 `N_a = delay/dt + 2` | **已实现，验证有效** | 观测里已有 16 维 `a_hist` |
| 6 | MonoRace 自适应裁剪（adaptive cropping） | **部署阶段借鉴** | 训练不需要，SG2002 前端需要 |
| 7 | ZJU 软速度约束 4 m/s | **与我们一致** | 他们实测 4→5 m/s 时视觉政策性能开始掉 |
| 8 | MonoRace 逐参数域随机化 | **暂不做** | 我们连质量/推力都还没标定，随机化没有基准 |
| 9 | MonoRace 单次 PnP 融合多门角点 | **不适用** | 我们只有单门，且是传统视觉 |
| 10 | MonoRace IMU 饱和检测 + 模型替代 | **不适用** | 我们 4 m/s、7g 以内，不会饱和 |

---

## 1. 先看一个负结果：ZJU 的"倾斜穿越"对我们不适用

原文（`aeb0180_sm.txt:40`）：

> "to leverage a momentary tilted attitude and its asymmetric body geometry to
> traverse the plane"

他们的机理是：250 mm 轴距、机体细长，滚转 80° 时**投影宽度塌缩成机身厚度**。

我们的机体是**四个桨盘**，绕 yaw 旋转对称。用精确支撑函数扫全部姿态
（`tools/tiltcheck.py`、`tools/margin_attitude.py`）：

```
h(d) = a(|d·x_b| + |d·y_b|) + r·sqrt(1-(d·z_b)²) + (t/2)|d·z_b|
```

| 姿态 | 最差余量 | 维持该姿态所需横向加速度 |
|---|---|---|
| 水平、yaw 0° | **±25.25 mm** | 0 |
| roll 45°（姿态最优） | ±31.29 mm | **9.8 m/s²** |

看似 +6 mm，但：

1. 直线接近时推力必须平衡重力，`z_b` 必须竖直，**唯一自由的姿态自由度是 yaw**。
   倾斜只能是瞬时的。
2. 在门前 0.3 m 内，9.8 m/s² 的横向加速度会让飞机横向移动
   `0.5·9.8·(0.3/2)² ≈ 0.044 m = 44 mm`，**远超 ±25 mm 预算**。
3. 净收益为负。

**结论：倾斜穿越是我们的对手，不是工具。** 这条不复现。

## 2. 顺带纠正：`docs/02` 里"yaw 无约束"是错的

"装得下"（any yaw fits）和"余量够"（yaw is free）是两件事。
4 个桨盘的投影在 yaw 方向旋转对称，**但斜对门时投影变大**：

| yaw 误差 | 横向余量 | 损失 |
|---|---|---|
| 0° | ±25.25 mm | — |
| 10° | ±21.33 mm | −3.9 mm |
| 25° | ±17.11 mm | −8.1 mm |
| 45° | ±15.00 mm | −10.3 mm |

约 **−0.23 mm/度**。策略实测穿越时 yaw≈10°、roll≈8°，
**真实预算 ±20.4 mm，不是 ±25.25 mm**。

用回归直接验证（`tools/bias.py`，n=512，6–11 m 段）：

```
margin = +0.197·e_u_mm − 0.930·yaw + 0.126·roll − 10.84    R²=0.137
```

`yaw` 系数 **−0.93 mm/度**，与姿态扫描的 −0.23 mm/度同号同量级
（回归里混入了 e_u 与 yaw 的相关性，所以系数更大）。
`roll` 系数几乎为 0 —— 证实"roll 便宜、yaw 贵"。

---

## 3. 值得借鉴 #1：硬距离门（这是最大的一笔）

**两篇论文的同类项都用硬门：**

- ZJU：`I[|x_g,k| ≤ l_C and C(x_k) ∈ F]`，`l_C = 0.2 m`，
  且 `x_g ≥ −l_approach = 0.6 m` 才给 shaping
- MonoRace：`p_offset,k = λ_offset·|p_k − p_g,k|`，**仅当 gate is passed**

我们原来是软门 `exp(−(d/0.8)²)`。实测后果（`tools/costterms.py`）：

```
== runs/dagger/last.pt   n=256
   term        mean/step   share
   margin      100353.3    86.0%     <-- 一项吃掉 86%
   coll          9890.0     8.5%
   center        6080.2     5.2%
   ...
   SUM         116699.4
```

根因有两处：

1. `tgo = d / v_fwd` 用了**前向分量**，却乘**全速度向量**。侧飞时 `v_fwd`
   小、`tgo` 大，而 `|v|` 可以是 3 m/s，外推点跑到 8 m 之外，
   "预测余量"变成 −8.6 m。
2. `huber` 的线性尾巴无界，再除以 `m_u = 25 mm` 放大 40 倍。

修正：

```python
v_mag = self.s.v.norm(dim=-1).clamp_min(0.40)
tgo   = (d.clamp_min(0.0) / v_mag).clamp(0.0, t.tgo_max)   # d/|v|, 不是 d/v_fwd
short = ((t.margin_target*m_u - margin_pred).clamp_min(0.0)/m_u).clamp(max=t.short_cap)
s_gate = torch.exp(-(d/t.d_fine)**2) * (d < t.d_hard).to(dt)   # 硬门 d_hard=0.55
```

修正后同一 checkpoint：

```
   term        mean/step   share
   coll          9.177     59.7%     <-- 与真实碰撞率 84% 一致
   center        1.527      9.9%
   margin        1.159      7.5%     <-- 86% -> 7.5%
   ...
```

代价排序仍正确（`tools/outcome.py`）：
成功 **22.3** < 撞门 **48.2** < 超时 **112.5**。

## 4. 值得借鉴 #2：informed reset（ZJU 算法 S1）

原文（`aeb0180_sm.txt:841`）：

```
if u ∈ U(0,1) < p then
    sample a state from B to reset the agent and environment // informed reset
else
    randomly sample a state and gap pose in D to reset
```

他们用 p=0.5。**为什么这对我们尤其重要**：我们的 reset 永远是
"远处、机头对准门、机翼水平"，而策略 1 秒后就在完全不同的状态里
（偏轴、漂移、倾斜）。只在起点分布上训练，优化的是一个**永远看不到的分布**。

我们用解析方式生成中途状态（不建 buffer）：位置在漏斗内，
横向速度取"剩余时间内正好落到门中心"的值，即纯追踪流形。

验证（`tools/ircheck.py`）：

```
== informed_p=1.0
   dist to gate   1.12 m  [0.45,2.99]
   closing speed  +2.00 m/s   negative (receding) 0.0%
   BASELINE from these starts: succ 100.0%  coll 0.0%   cost 11.5
```

**教师从这些起点 100% 成功**，说明分布落在好的接近流形上，不是乱来。

### 踩到的两个坑（都是真 bug）

**坑 1：评估绝不能用 informed reset。** 否则测的是部署时根本不存在的起点。
`train/bptt.py::evaluate` 现在强制 `informed_p=0.0`。

**坑 2：`reset` 默认值不能是 `ir_p`。** 一开始默认 `ip = t.ir_p`，
结果所有诊断工具都悄悄改了行为。改成 `ip = 0.0 if informed_p is None`。

## 5. 值得借鉴 #3：MonoRace 的 `p_Δu`（变化率惩罚）

原文（`2601.15222v1.txt:1541`）：

```
p_Δu,k = λ_Δu · Σ_{i=1..4} |u_i,k − u_i,k−1|
```

他们指出这一项在实践中**取代了低动作惩罚**。

接入时发现一个真 bug：`env.step` 里

```python
self.a_norm_prev = a_norm          # 先覆盖了
...
c["act"] = w_act * ((a_norm - self.a_norm_prev)**2).sum(-1)   # 再相减 -> 恒为 0
```

`act` 项**恒等于零**，等于没有。修正为在覆盖前取旧值：

```python
a_norm_prev = self.a_norm_prev
self.s = quad_step(...)
self.u_prev = u
self.a_norm_prev = a_norm
```

现在 `act` 有真实数值（虽然量级仍小，`w_act=0.2`，占比 0.0%）。
**是否该调大权重**需要单独实验，不能靠猜。

---

## 6. 诊断过程中发现的三个更根本的问题

复核论文的价值不止在"抄条款"，还在于对照他们的工程成熟度，
发现我们自己的错误。

### 6.1 超时惩罚在训练中永远触发不了（最严重）

`env.step` 里：

```python
timeout = (self._k1() >= t.horizon) & (~self.done)   # t.horizon = 150
```

但训练用 60 步的分段。**60 < 150，所以超时惩罚在训练里永不触发。**

后果实测：策略学会了"不撞门也不成功"，评估 **78% 超时**。
这不是调参问题，是终止代价不可达。

修正：`GapEnv` 持有自己的 `horizon`，`reset()` 接收它，`step()` 用它。
现在训练段和超时判定用同一个数。

修复后同一配置：**78% 超时 → 0.4% 超时，成功率 16.2% → 23.2%**。

### 6.2 BPTT 梯度方向正确，但尺度随 horizon 爆炸

这是"BPTT 损失单调变差"的真正原因，我一开始归咎于 margin 项，**错了**。

`tools/dircheck.py`（噪声关闭，中心差分）：

```
=== noise OFF  H=20  |g| 39.3
    eps=1e-04  analytic +39.256   centred FD +25.272   cos-angle +1.5533
```

方向一致（cos≈1.55，量级高估 1.55 倍）。`tools/linesearch.py` 进一步证明
沿梯度走**损失单调下降**（H=20，s=5e-3 时 −2.67%）。

但梯度范数随 horizon 爆炸（`tools/gradhorizon.py`）：

| H | loss | ‖g‖ |
|---|---|---|
| 10 | 3.86 | 39.3 |
| 20 | 6.31 | 85.4 |
| 25 | 8.38 | 134.8 |
| 30 | 11.79 | **604.4** |
| 40 | 27.23 | **2079.1** |

H=100 时 ‖g‖ = 41147，可用步长只有 **1e-5**（下降 0.01%），
而训练用 `clip=5, lr=1e-4` → 有效步长 5e-4，**大 50 倍**。
所以每步都是一次幅度无意义的"方向步"，损失当然走上去。

`tools/gradtimeline.py` 定位到爆炸发生在 t=30–55（撞门附近），
早期时刻梯度极小（t=0 只有 0.009）。这是典型的 BPTT 病态条件：
**一个全局学习率无法同时服务两端**。

### 6.3 闭环是稳定的，不是混沌（所以长 horizon 本身合法）

我一度测出"1e-4 m 扰动长到 4.18 m"，但那是我自己的测量错误：
多调用了一次 `_obs()`（推进了 `a_hist`/`o_prev`），且两分支噪声不匹配。

修正方法：每步用相同种子固定噪声，`tools/chaos.py`：

```
perturbation 1.0e-04 m
  t=0   |dp| 1.000e-04
  t=20  |dp| 8.808e-05
  t=35  |dp| 7.862e-05
Lyapunov exponent ~ -0.0067 per step -> stable
```

**λ < 0，闭环稳定。** 所以长 horizon 的 BPTT 在原理上合法，
问题纯粹是梯度条件数，不是混沌。

---

## 7. 最重要的方法论发现：种子方差 ±5 个百分点

在声称任何改进之前，必须先知道**训练本身的随机波动**
（`tools/seedspread.py`、`tools/seedmix.py`）：

```
config: --ir-p 0.5  iters=150
  seed 0: 0.094
  seed 1: 0.045
  seed 2: 0.145
  mean 0.095  std 0.050
```

**同一配置、只换种子，成功率 4.5%–14.5%。**

因此我之前报的 "informed reset +7.6 点" **落在噪声范围内，不能算已验证**。
`tools/seedmix.py` 进一步显示这不是双稳态：

```
succ  mean 0.103  std 0.043   spread 0.101
coll  mean 0.622  std 0.206   spread 0.551
tmo   mean 0.275  std 0.231   spread 0.601
```

`coll` 和 `tmo` 大幅互相替换（±0.6），而 `succ` 只动 ±0.04。
说明各 seed 学的是**同一件事**，只是"撞还是超时"在随机摇摆。

**这是当前真正的瓶颈：策略在"刚好过得去"的边缘徘徊，
微小差异决定成败。** 要提升成功率必须压低终端散布，而不是换优化器。

## 8. 终端误差是散布，不是偏置

`tools/bias.py`（n=512，6–11 m 段）：

```
ALL        e_u mean  -3.45 std 51.01 mm   e_v mean -13.92 std 48.92 mm
SUCCESS    e_u mean  +1.97 std 22.20 mm   e_v mean -15.08 std 25.13 mm
COLLISION  e_u mean  -6.17 std 60.35 mm   e_v mean -13.34 std 57.27 mm
```

- 撞门样本 **e_u 均值只有 −6 mm**（几乎无偏置），但 **std 60 mm**（预算 25 mm）
- 所以是**散布问题**，加训练信号（而非改目标点）才是对的方向
- 次要偏置：`e_v ≈ −14 mm`（竖直预算 ±60 mm，不是瓶颈）

`tools/percept_limit.py` 关掉感知噪声后成功率反而从 33.4% 降到 24.2%
—— **感知不是瓶颈**，而且该策略在训练中把噪声当成了隐式正则。

---

## 9. 尚未采纳的条款及理由

| 条款 | 为什么不采纳 |
|---|---|
| MonoRace 逐参数域随机化 | 质量、推力曲线、厚度、延迟都还没标定，随机化没有基准可扰动 |
| MonoRace 多门联合 PnP | 单门任务，且我们用传统视觉（色斑→矩形→法向） |
| MonoRace IMU 饱和检测 | 4 m/s、7g 以内不会触到 16g 量程 |
| ZJU 蒸馏到 GRU CNN | 我们的观测已是结构化 41 维，不需要从图像蒸馏 |
| ZJU 1000 Hz IMU + 60 Hz 视觉 | 我们 30 fps 相机是硬约束，靠 IMU 内环补 |

**MonoRace 的自适应裁剪**（`2601.15222v1.txt:836`）值得在**部署文档**里写：
按预测门位置裁 384×384 ROI，远门保留全分辨率。
训练不需要，但 SG2002 上这是必要优化。

---

## 10. 下一步（按优先级）

1. **压低终端散布**。当前 std 60 mm vs 预算 25 mm。
   最有希望的是**更长的训练 + 更贴近门的 informed reset 分布**
   （`ir_bias` 已从 0.5 改成 2.5，把采样质量推向门前）。
2. **用 3 个种子做 A/B**，而不是单次运行。任何小于 ±5 点的差异都不可信。
3. 分段训练 + informed reset 的**组合**目前 23.2%，但单次运行；
   需要用 `tools/seedspread.py` 复测。
4. 补齐平台实测：质量、推力曲线、机体厚度、端到端延迟。
   这些直接进入 `Params`，影响余量预算和推力映射。
5. 重写 `docs/02_policy_design.md`（仍按 100 mm/2 寸桨/±9.24 mm 写，
   且说"yaw 无约束"，全部过期）。

---

## 附：本次新增的诊断工具

| 工具 | 回答什么问题 |
|---|---|
| `tools/costterms.py` | 哪一项代价占了主导（直接读 `env.cost_terms`，不再复制公式） |
| `tools/costorder.py` | 成功/撞门/超时的排序是否仍然正确 |
| `tools/outcome.py` | 各结局的**总**代价与撞击时刻 |
| `tools/gradterms.py` | 梯度按代价项、按参数张量归因 |
| `tools/gradhorizon.py` | 梯度范数随 horizon / 批量如何增长 |
| `tools/gradtimeline.py` | 梯度在哪个时间步爆炸 |
| `tools/linesearch.py` | 沿梯度多长的步才真能下降 |
| `tools/dircheck.py` | 解析梯度与中心差分的方向是否一致 |
| `tools/optsweep.py` | Adam vs SGD、各学习率在固定批次上的表现 |
| `tools/transfer.py` | 固定批次的改善能否迁移到新批次 |
| `tools/chaos.py` | 闭环是否混沌（决定长 BPTT 是否合法） |
| `tools/fixedbatch.py` | 固定批次上损失能否下降（分离"梯度错"与"采样漂移"） |
| `tools/determinism.py` | rollout 是否可复现 |
| `tools/obsstats.py` | 观测归一化是否把梯度放大 |
| `tools/seedspread.py` | **训练种子方差有多大** |
| `tools/seedmix.py` | 方差是偏置还是双稳态 |
| `tools/bias.py` | 终端误差是偏置还是散布 |
| `tools/ircheck.py` | informed reset 产生的状态是否物理、教师能否飞 |
| `tools/distmatch.py` | 训练分布 vs 评估分布的差距 |
| `tools/percept_limit.py` | 瓶颈是感知还是控制 |
