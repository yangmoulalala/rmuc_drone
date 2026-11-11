# AGENTS.md —— 项目记忆（给后续 AI / 协作者）

> 这份文件是**唯一的项目记忆**。读完它再动手，可以避免重复踩已经踩过的坑。
> 最后核实时间：2026-11-11 01:45（数字都标了产出它的工具，可复现）。
> **当前状态一句话：宽 192 MLP + DAgger，held-out 3 种子 97.3% ± 0.2%（§9 #12）。**
> 这里只写"背景 + 框架 + 已核实的事实"，不含未验证的设想。

---

## 0. 一句话

用**可微分仿真 + BPTT**训练一个**极小 MLP 策略**，让一架 70 mm 轴距四旋翼
从 15 m 外、任意方位起飞，沿漏斗形收敛轨迹，**尽量快**地穿过 **140×140 mm
静态门框**。最终交付物是**策略权重**。

---

## 1. 硬件与硬约束（这些决定了一切设计）

| 项 | 值 | 来源 |
|---|---|---|
| 轴距 | 70 mm（电机对对角） | 实测 |
| 桨径 | 40 mm（1.5 寸） | 实测 |
| 相机 | 2560×1440 @30 fps，FOV D90 / H81 / V51 | 实测 |
| 机载算力 | SG2002，1 TOPS NPU，RISC-V C906，256 MB | 定死 |
| 飞控 | Betaflight，允许 ACRO，`MSP_SET_RAW_RC` @250 Hz | 定死 |
| IMU | 只有 IMU，**无磁力计** | 定死 |
| 速度范围 | **1–4 m/s**（明确不是 8 m/s） | 用户 |

推论（务必记住）：

1. **BF 保留 8 kHz 内环 PID**，我们只以 250 Hz 下发 `[T, ωx, ωy, ωz]` 这种
   CTBR 量级指令。所以仿真里的执行器模型是"一阶滞后 + 限幅"，不是电机模型。
2. **没有磁力计 ⇒ 观测必须偏航无关（yaw-invariant）**。所有特征只用重力方向、
   机体角速率、门在机体系下的量。绝不能出现"世界系坐标"。
3. **不估全局位置、不用 EKF**。不许出现 `p_world` 之类特征。
4. **SG2002 只有 1 TOPS** ⇒ 策略必须极小。当前最佳用 **2×192** tanh MLP ≈ **45.6k 参数**，INT8 约 46 kB；2×96 = 13 828 参数（42 维输入；41 维时 13 732）
   （`train/bptt.py` 启动时打印），INT8 约 26 kB。
5. 相机 30 fps ⇒ 控制 30 Hz，`dt_ctrl = 1/30`。

---

## 2. 任务几何与"余量预算"（本项目的核心物理）

机体是**四个桨盘**，绕 yaw 近似旋转对称。门内净宽 140 mm。

```
footprint span (yaw 0°)     : 89.5 mm   -> 横向余量 ±25.25 mm
footprint span (yaw 45°)    : 110.0 mm  -> 横向余量 ±15.00 mm
vertical margin             : ±60.0 mm
f = 1499 px ; 门宽 @15 m = 14 px, @3 m = 70 px
垂直 FOV 51.3° ; 角点限距 146 mm
```

`python -m sim.params` 会直接打印这张表。

**关键认知（踩过的坑）**：

- "yaw 任意角度都能塞进去"（fits）**不等于**"yaw 是免费的"。余量随 yaw 误差
  下降约 **0.23 mm/度**：yaw 10° → ±21.3 mm。
  回归式：`margin = +0.197·e_u_mm − 0.930·yaw + 0.126·roll − 10.84`（R²=0.137）。
  ⇒ yaw 很贵，roll 几乎免费。
- **实际可用的预算不是 ±25.25 mm**。按实际飞行姿态（yaw 10°、roll 8°）算约
  **±20.4 mm**。做误差预算时用这个数。
- ZJU 论文的"倾斜穿越（tilted traverse）"**对我们不适用**：他们的机体细长，
  滚 80° 时投影塌成机身厚度；我们是四个桨盘，倾斜只会把投影**撑大**。
  实测最优姿态只多 +6 mm，却要 9.8 m/s² 横向加速度，在 0.3 m 处把飞机
  推开 0.044 m —— 净亏。（工具：`tools/tiltcheck.py`、`tools/margin_attitude.py`）

---

## 3. 架构：两级分工（这是本项目的"框架"层面决定）

```
远距(>2~3 m)                     近距(<2~3 m，交接)
传统视觉 + 纯追踪          ──►    学习策略（本文档的重心）
  · 色块 -> 像素坐标              · 吃 42 维观测
  · 4 边拟合 -> 矩形 + 法向       · 输出 [T, ωx, ωy, ωz]
  · 纯追踪 + 常量前向速度          · 30 Hz，2×192（~46k 参数）
```

理由（不是偏好，是约束推出来的）：

- 15 m 处门只有 **14 px**（处理分辨率 1280 宽下约 10 px），
  **只够做一个色块质心**，给不出法向、给不出可靠尺度。所以远距必须是传统方法。
- 近距需要的是"毫米级横向修正 + 姿态/角速率协同"，规则法收益递减，学习法合适。
- **两段都必须被消费**：观测里既有 `uv/log_r/aspect`（远距可用），也有
  `n_b/o_b/o_dot`（近距才有意义）。`mode` 通道显式告诉策略现在是 blob 还是 quad。
- **交接点 2–3 m**：门宽 ≈70–105 px，`quad_ok` 开始可靠（`min_quad_px=15`）。

**终端感知必须是边/线驱动，不是角点驱动**。角点在近距会飞出画面；
`corner-limit dist = 146 mm` 说明最后 15 cm 四个角必然部分出画。

---

## 4. 仿真器（`sim/`）—— 一个文件一个职责

### 4.1 `sim/params.py`
唯一参数源（dataclass），`load("cfg/x.json")` 覆盖。
`__main__` 打印余量表 + yaw 误差表 + 门宽像素表。
所有 `TODO` 标记的都是**还没实测**的量（见 §9）。

### 4.2 `sim/quad.py` —— 可微分动力学
- 一阶推力/角速率滞后（`tau_thrust`, `tau_rate`），`n_sub=4` 子步积分。
- **分数延迟**：`step(..., u_old, delay_extra, dr)`。
  镜头→电机的总延迟 `delay_s = 0.055`（其中 1 个控制步是 ZOH 结构延迟，
  余下 0.0217 s 用 `u_old` 在子步内执行）。**不要把它简化成整帧延迟**，
  整帧 = 33 ms 会系统性低估延迟。
- 逐 episode 域随机化 `dr = {mass, thrust_gain, drag_scale, tau_scale}`，
  策略看不到这些量，必须鲁棒。

### 4.3 `sim/camera.py` —— 前视感知（**不是**学出来的）
- 所有像素量都在**处理分辨率**（`proc_width=1280`）下标定，投影在传感器
  像素下做，两者用 `sc = width/proc_width` 换算。
- 两种模式：`blob_ok`（质心可用）/ `quad_ok`（四边都进画且宽度 ≥ `min_quad_px`
  ⇒ 才给法向）。法向噪声随表观尺寸 ~1/width 增大（`n_noise_deg`/`n_ref_px`）。
- 噪声主开关 `self.noise`，`reset()` 里用 `noise=False` 出首帧（干净），
  `step()` 里 `noise=True`。诊断脚本必须显式对齐这一点，否则结论会变。
- 尺度由表观面积反推：`z_est = f·W/√A`，远距乘性噪声极大（15 m 处基本没用）。

### 4.4 `sim/env.py` —— `GapEnv`（全部逻辑的所在地）

**观测 42 维，全部 yaw-invariant**（2026-11-10 起；之前是 41 维，旧 checkpoint 不兼容）：

```
 0-2   g_b      机体系重力方向
 3-5   w        机体系角速率
 6-7   uv       门中心归一化像素
 8     valid    本帧是否有检测
 9     log_r    表观尺度反推的距离代理（对数）
10     aspect   表观宽/高 − 1
11-13 n_b      门法向（机体系，mode==0 时为 0）
14     mode     1 = 完整矩形, 0 = 只有色块
15-16 uv_prev  上一帧中心（丢帧时 ZOH）
17     dlogr    1 帧 log_r 变化
18     age      丢帧计数（clip 5）
19-34 a_hist   最近 4 帧归一化动作（对应 55 ms 延迟）
35-37 o_b      相机→门 的机体系向量（米）
38-40 o_dot    滤过的 o_b 一帧差分（相对速度，α=0.4，clip ±15，加 σ_v 噪声）
41    k_hat-1  在线推力效率估计 k=gain·m_nom/m_true（IMU 比力 vs 已执行推力，EMA α=0.15）
```

- **o_b 用逆投影（像素→单位射线→机体系×距离）**，所以对相机 12° 安装倾角
  免疫。**不要用 `uv*range`** ——12° 倾角会凭空造出 `tan12°·range`
  的竖直误差（0.21 m/米），比整个门还大。这个 bug 犯过一次（见 `tools/vis.py`）。
- 41 维而不是 35 维，是因为 `tools/infocheck.py` 证明 2×96 MLP **无法**
  自己从像素+尺度里构造出公制量（它没有足够容量/结构做除法与三角）。
  所以直接把 `o_b / o_dot` 喂进去。**别再尝试削回 35 维。**
- 代价：累加进 dict `c = {}`，同时留 `self.cost_terms`（detached，诊断用）与
  `self.cost_live`（带图，梯度归因用）。**诊断脚本必须读这两个，不要复制公式**，
  复制一定会漂移。
- 结局判定：`success = crossed & margin>=0`；`hit = crossed & margin<0`
  （**"穿过门平面且重叠"才叫撞**，不是"靠近就算撞"—— 旧版"靠近即撞"被策略
  利用来"停在门旁边永不穿越"）。
- `timeout = kstep+1 >= self.horizon`，而 `self.horizon` 由 `reset(horizon=...)`
  设置。**训练用的 horizon 和 rollout 循环上界必须是同一个数**，否则超时惩罚
  永远不可达（这个 bug 让"悬停到窗口结束"成为最便宜行为）。
- `reset()` 的 `informed_p` **默认 0.0**（不是 `task.ir_p`），这样诊断脚本不会
  悄悄改变分布。
- `reset_where(mask, ...)`：只重置到期的那几个 env，其余继续飞（截断 BPTT 用）。
- `detach_state()`：切图但不重置 episode。
- **informed reset（ZJU Algorithm S1）**：以概率 p 从中途状态起步。
  距离 `d0 = d_lo + (d_hi-d_lo)·u^ir_bias`，`ir_bias=2.5` 把质量压向门前；
  横向偏移是高斯的（`ir_spread`）；横向速度取"剩余时间内归零"的纯追踪值。
  `d_lo` 必须永远是 `ir_d_min=0.45 m`——曾经把它抬到 0.9 m，
  结果每个宽带都丢掉了整个近场种群，也就是**决定成败的那一段**。

### 4.5 `sim/expert.py` —— 特权几何控制器
读**真值**门位姿与状态，常量前向速度 + 纯追踪 + 级联姿态控制。
推力用 `env.k_hat` 修正（与策略观测第 41 维是**同一个**估计器）。
不修正：79.6%；用 k_hat：**100%**（TEST_SEED，n=1024，cfg/tuned，DR+55 ms）。
⇒ 原来 ~20% 的失败**全部**来自 ±10% 质量/推力失配，不是延迟、不是感知。
用途：① 证明环境可解；② 学习策略的对照基线；③ 观测归一化/BC 的状态来源。
**它不可部署**（用了真值），部署基线必须只用 42 维观测。

---

## 5. 训练（`train/`）

### 5.1 `train/policy.py`
2×96 tanh MLP → 4 维 `tanh` 输出，**归一化均值/方差是 baked-in buffer**
（部署时就是两次矩阵乘 + 一次缩放）。动作约定：`a[0]=2T/Tmax−1`，
`a[1:]=ω/ωmax`。

### 5.2 `train/bptt.py` —— 截断 BPTT + 连续 episode（当前唯一主入口）

```
python train/bptt.py --envs 256 --iters 600 --cfg cfg/tuned.json --out runs/x
```

- 一批 episode **跨迭代连续飞**。每次迭代：推进 `--seg` 步 → 反传这 `--seg` 步
  的代价 → 一步优化 → `env.detach_state()`。到期的 episode 用 `reset_where` 单独重开。
- 为什么必须这样：旧的 `--segmented` 每迭代**重置整批**且只模拟前 `seg` 步
  （0.67 s），远距起点全部超时、策略从没见过 1 s 之后到门的那些状态，
  于是学会了"盲目加速"（评测 9 m/s 撞框，1% 成功率）。`--segmented` 现在
  只是被忽略的兼容参数。
- 为什么必须截断：梯度范数随 horizon 爆炸（H=20→85，H=30→604，H=40→2079，
  H=100→41147）。H=100 时可用步长比 20 步小 ~50×。
- 课程（`CURRICULUM`，按迭代比例）：`1.5–3 m/150 步 → 1.5–6/220 →
  1.5–11/300 → 1.5–15/360`。换阶段时整批重开。
- 观测归一化用**专家 rollout 在所有距离段**的统计量，`std` 有 **0.05 下限**
  （否则近似常量的通道会被放大 1000×）。
- 评估纪律（**别破坏**）：
  - 评测**永远** fresh start（`informed_p=0.0`）+ **完整 horizon**。
  - 选模型用 `SEL_SEED=1234`，最终上报用 `TEST_SEED=98765`（held-out）。
  - 打印 BANDS 分段成功率（`1.5-3 / 3-6 / 6-11 / 11-15`）。

### 5.3 `train/bc.py` / `train/dagger.py`
行为克隆 / DAgger。**这是当前的主训练路线**（见 §7 #15、#16 与 §9 #11、#12）；BPTT 只用于诊断。

```
python train/bc.py     --cfg cfg/tuned.json --envs 1024 --iters 3000 --out runs/bc_v2
python train/dagger.py --cfg cfg/tuned.json --init runs/bc_v2/last.pt --rounds 5 --out runs/dg
python train/dagger.py --cfg cfg/tuned.json --resume runs/dg --rounds 10 --out runs/dg   # 续训
```

- 每轮结束写 `last.pt`、`best.pt`（按 SEL_SEED 成功率）和 **`dataset.pt`**（聚合的
  专家数据 + 所有轮的学生状态，原子写入）。
- **`--resume <dir>`**：同时加载该目录的 `last.pt` 和 `dataset.pt`，轮次编号接着走
  （学生采样种子 = 全局轮次+1，不会重采上次的 episode）。
  **不要用 `--init` 续训**——那会丢掉数据集，第 0 轮退化成纯 BC
  （实测 v3 第 0 轮 31.8% → 7.6%，之后要 3 轮才爬回来）。
- `--resume` 时若 `cfg` 与数据集采集时不同会打印 WARNING（标签来自不同的仿真）。
- 数据集上限 `--max-data`（默认 400 万，超出随机下采样）；400 万条约 0.7 GB。

---

## 6. 已核实的事实（可以直接引用，附产出工具）

| 事实 | 数值 | 工具 / 条件 |
|---|---|---|
| 特权专家可解性 | **succ 0.799, coll 0.201, v_gate 1.85 m/s, margin +18.6 mm, t_cross 5.08 s** | `train/bptt.py --no-baseline` 的 BASELINE 行，TEST_SEED，1.5–15 m，cfg/tuned |
| 专家按距离段几乎不衰减 | 1.5-3: 0.816 / 3-6: 0.816 / 6-11: 0.816 / 11-15: 0.820 | 同上 `bands=` |
| 代价排序正确 | 成功 31.65 < 撞 47.57~63.77 < 超时 114.50 | `tools/costorder.py`（`Params()` 默认，horizon 150） |
| 悬停代价 | 113.37（horizon 150, d0∈[1.5,3]） | `tools/costcheck.py` |
| 偏移扫掠的物理一致 | offset 0→±18.6 mm，20 mm→71.5%，25 mm→30.9%，40 mm→0% | `tools/costorder.py`，与 ±25.25 mm 预算自洽 |
| 训练种子噪声地板 | success 标准差 **±5 个点**（4.5%–14.5% @150 iters） | `tools/seedspread.py`（**需先清 `__pycache__`**） |
| 方差不是双稳态 | `coll`/`tmo` 互换 ±0.6，`succ` 只 ±0.04 | `tools/seedmix.py` |
| 终端误差是**散布**不是偏置 | `e_u` 均值 −6 mm，std 60 mm（预算 25 mm）；`e_v` 均值 −14 mm | `tools/bias.py` |
| 瓶颈不是感知 | 关噪声 24.2% vs 开噪声 33.4% | `tools/percept_limit.py` |
| 闭环稳定 | λ≈−0.007/步（长 BPTT 理论上合法） | `tools/chaos.py` |
| 梯度方向正确 | 与中心差分余弦 ≈1.55 | `tools/dircheck.py` |
| 线搜索单调下降 | 是 | `tools/linesearch.py` |

**重要反直觉事实（本次新测）**：
**一个刚初始化、`lr=0`（一步都没更新）的策略，闭环里就会以 6.5 m/s 撞框**
（succ 0.000 / coll 0.566 / tmo 0.436，SEL_SEED，1.5–15 m）。
所以 **"it=0 时 eval=0%" 说明不了训练循环有问题**，它反映的是初始化本身。
机制上很可能是：末层权重被 `×0.1` 压小，但隐层在**分布外归一化输入**上饱和，
输出偏置仍能被推到 ~O(1)，油门就被顶满。**以后看训练曲线，先看 it=0 的
绝对水平，再谈斜率。**

---

## 7. 已确认的负结果 / 陷阱清单（省时间用的）

1. **`margin` 项曾占 86% 总代价**（是自洽解的 4000 倍）：因为 `tgo` 用了
   `d/v_forward` 却乘整个速度矢量，横向飞行时外推出去几米。
   修法：`tgo = d/|v|`、硬距离门 `d < d_hard=0.55`、`short` 上截 `short_cap=3.0`。
2. **`act` 项曾恒为 0**：`a_norm_prev` 在相减之前就被覆盖了。
3. **超时惩罚曾不可达**：`timeout` 用 `t.horizon(150)`，而训练段只有 60 步。
4. **`center` 项曾用常量尺度 0.2 m**：13 m 处 5 m 横偏每步罚 ~25，
   于是"慢慢飞成功"比"快速撞"更贵，BPTT 老老实实学会了撞。
   修法：尺度随距离增长 `l_c = l_pred + center_k·d`（远距=角度误差，
   近距=公制误差）。
5. **`--segmented` 旧模式**（每迭代重置 + 只跑前 seg 步）：见 §5.2。
6. **`__pycache__` 陈旧**曾让三次"独立"实验返回**逐位相同**的结果。
   **改完代码先清缓存再信数字。**
7. **`uv*range` 特征**：见 §4.4，相机倾角会凭空造误差。
8. **`camera` 倾角符号**、**`uv_prev`** 都曾错，已修。
9. **ZJU 倾斜穿越**：见 §2，净亏。
10. **完整 horizon 的全量 BPTT 不现实**：不是"理论上不行"，而是步长被压到 1e-5
    量级（降 0.01%），等于不学。
11. **单次运行不能证明任何 <10 点的改进**（种子噪声 ±5 点）。要 A/B 就 3 个种子。
12. **`cross` 项曾从未进入损失**（在 `sum(c.values())` 之后才赋值），且无上限
    （门框外穿面 ~10⁴）。现在所有项在 step 末尾统一求和；`test_fixes.sh`
    断言 `cost == Σcost_terms`。**新增代价项必须放在求和之前。**
13. **`sigma_v` 曾不生效**（算了 `o_dot_obs` 却拼了 `o_dot`）。旧 `test_fixes.sh`
    只查维度=41 所以没发现；现在的测试检查噪声确实改变观测。
14. **随机初始化 + BPTT（截断、4096 envs、400 iters）从 fresh start 学不会接近**
    （2026-11-10，cfg/tuned，`w_prog=0`）：fresh 起点 100% 超时——策略倾斜 ~29°
    向**远离**门的方向加速到 4 m/s。原因：`tgo` 在 `v_close<0.4` 时被 clamp，
    远离门时对速度**零梯度**；只有 informed 起点（自带 2 m/s 初速）能成功。
    修法：`w_prog=2.0`（势函数 `d−d_prev`，远离时仍有梯度；成功<撞<超时排序不变，
    `tools/costorder.py` 已复核）。
15. **BC 动作 MAE 0.025 ≠ 能飞**：`runs/bc_v2`（专家数据、DR+55 ms 延迟）闭环
    0% 成功、9 m/s 撞框。沿 BC 轨迹看，第 6 帧起 `ωx` 误差 0.14→0.7、倾角
    飙到 60°——典型复合误差。**BC 只能当 DAgger 的初值，不能单独用。**
16. **DAgger 能把策略带到接近专家**（2026-11-10，cfg/tuned，SEL_SEED，1.5–15 m，
    fresh start，完整 horizon）：v2 共 5 轮 0%→0.6%→0.6%→9.8%→20%→31.8%；
    v3 从 v2 续 10 轮，第 5 轮左右到 **75.6%**、v_gate 1.87 m/s、余量 +15 mm
    （专家同条件 ~80%）。第 3 轮时穿门误差 e_u ±124 mm vs 专家 ±5.5 mm
    （`tools/crosserr.py`），失败主因是散布不是偏置。
    **注意**：v3 是在 `--resume` 加入之前启动的，没有 `dataset.pt`，不能续训。
    **v3 最终（第 10 轮）held-out**（TEST_SEED=98765，n=1024，cfg/tuned）：
    学生 **0.747** / coll 0.253 / v_gate 1.88 / margin +16.2 mm，
    分段 1.5-3: 0.680 · 3-6: 0.836 · 6-11: 0.818 · 11-15: 0.848；
    专家同条件 0.796，分段全部 ~0.83。
    ⇒ 中远距已追平专家，**差距全在 1.5–3 m 的近距起点**（0.68 vs 0.83）。
    单次运行，未做多种子。
17. **从 v3 做 BPTT 微调，4 种配置全部退化**（2026-11-10，cfg/tuned，SEL_SEED 初值 79.7%，
    `best.pt` 保留初值，所以 v3 没有被覆盖）：

    | 配置 | it≈25 SEL 成功率 | v_gate | 备注 |
    |---|---|---|---|
    | lr 3e-5 / 1e-4 / 3e-4，布尔碰撞罚 | 38% / 1% / 发散 | 2.2–2.7 | 3e-5 到 it=75 只剩 7% |
    | lr 3e-5 + `coll_soft=3mm` + `--bc-weight` 0/3/30 | 23% / 44% / 38% | 2.1–2.3 | bc30 的 gnorm 涨到 7331 |
    | 只用门前 informed 起点（`cfg/ft_near.json`）bc 0/3 | 25% / 12% | 1.7 | 训练窗口成功率 0.45→0.59，但 fresh 评估 **各段一起掉到 ~0.26** |

    已确认的机理：
    - 布尔 `hit*coll_penalty` 的 pathwise 梯度**严格为 0**（`tools/gradsplit.py`），
      BPTT 看不到撞框概率上升，只看到 time/tgo 的提速收益 → 漂向更快、更不准。
      `coll_soft` 把 `term` 的梯度从 0 变成 487，**但单独不够**。
    - 微调后的策略**真实期望代价更高**（6–11 m：48.9 → 76.4，`tools/costbreak.py`），
      所以不是代价函数在鼓励撞框，而是优化跑偏。
    - 解析梯度与有限差分方向一致，量级偏大 ~1.3×（H=10/20/40，v3，门前起点）。
    - 门前 informed 起点上能改进，但不迁移到 fresh 起点：**解析生成的 informed 状态
      不在 v3 实际飞出的状态流形上**（ZJU S1 原文是从 buffer 采样真实访问过的状态）。

    **结论（当时）：BPTT 微调全部退化，DAgger v3 保持最佳（74.7%）。之后的提升全部来自 DAgger 本身，见 §9 #9–#12。**
    保留的改动：`coll_soft`（默认 3 mm，成功<撞<超时排序已复核）、`--bc-weight`
    （锚点只约束当前步，`policy(obs.detach())`）、`--init` 时把初值作为 best 基准。

**训练加速（2026-11-10 实测，RTX 4060 Ti）**：单步耗时与 env 数几乎无关
（256→16384 都是 ~35 ms/步 fwd+bwd，launch-bound），故 `--envs` 默认 4096。
`torch.compile(quad_step)`：41→25 ms/步，梯度 cos 0.99999994；
compile 整个 `env.step` 会因 `self.k`/`o_prev is None` 反复重编译，反而更慢；
compile `observe` 也更慢。`--no-compile` 关闭。大 batch 结果与旧 256-env 不可比。

---

## 8. 文件地图 / 常用命令

```
sim/     env.py(42维观测/代价/DR/延迟/k_hat/informed reset) params.py quad.py camera.py expert.py
         preflight_check.py(硬件可行性, 先跑这个)
train/   dagger.py(**主训练入口**，--resume/--near-weight/--band-mult/--seed) bc.py policy.py
         bptt.py(截断 BPTT，现在只用于诊断与对照)
tools/   40+ 诊断脚本，见 docs/03 附录的索引表；另有：
           diff_bak.sh        与 *.bak_review 比对（必须 --strip-trailing-cr）
           verify_claims.sh   核查文档里提到的文件是否真的存在
           launch.sh / dg_variant.sh / dg_from_bc.sh   tmux 后台启动 BC→DAgger（可续训）
           eval_seeds.py      多 checkpoint 的 held-out 分段评估（均值±std）
           crosserr.py / failstart.py / imitfloor.py / noiseabl.py / gradsplit.py / costbreak.py
                              穿门误差 / 失败起点画像 / 按距离的模仿误差 / 噪声消融 / 梯度归因 / 代价按结局拆分
           collect_viz.py + build_report.py + report_template.html   → runs/report.html
           replay.py + build_replay.py + replay_template.html        → runs/replay.html（3D 逐帧回放）
           check_replay.py   断言 replay 的结局计数与 train/bptt.evaluate 逐位一致
deploy/  obs_state.py(42维观测状态机参考实现) policy.c(无依赖前向, 1.5KB scratch)
         export_c.py(权重→C 数组, fp32/int8 per-channel) policy_bench.c
         test_obs.py / test_c.sh / test_exact.py / test_conventions.py /
         test_closed_loop.py / test_ab.py   ← 四层验证
         README.md(数据契约：42 维逐通道 + 输出 + 待办)
cfg/     tuned.json（**当前唯一调过的超参集**）
docs/    01_framework.md  02_policy_design.md(2026-11-11 已按当前状态重写) 03_paper_review.md 04_fixes_applied.md 05_review_fixes.md
refer/   三篇参考论文 + txt/（pdftotext -layout 抽取）
runs/    历史实验（**跨代码版本不可比**，见下）
```

环境（Windows 主机 + WSL）：

```powershell
# 一律走 .venv，且多命令写成 .sh 脚本再调用（PowerShell 会吃掉嵌套引号）
wsl -e bash -c "cd /home/yang/drone && .venv/bin/python -m sim.params"
wsl -e bash /home/yang/drone/tools/xxx.sh
```

**历史 runs 的可用性**：`runs/` 下绝大多数 `log.json` 是旧 schema
（没有 `eval_sel` 字段），而且是在**旧参数**下跑的（延迟 33 ms、无 DR、
无处理像素噪声、旧代价）。**不要把 23.2% 这类旧数字当作当前水平引用。**
只有 `runs/smoke_mem`、`runs/smoke_fix`、`runs/mem_baseline`、`runs/mem_lr0`
带当前 schema。

---

## 9. 未决 / 阻塞项

1. **平台实测缺 5 个数**，直接进 `sim/params.py`：
   质量、推力（台架）、机体厚度、端到端延迟、推力曲线。
   现在的 0.060 kg / 2.8 N / 20 mm / 55 ms 全是 TODO 占位。
   在这些数出来之前，任何"仿真成功率 → 真机成功率"的换算都是假的。
2. ~~`docs/02_policy_design.md` 过期~~ **已解决（2026-11-11）**：按当前状态重写（opencode/deepseek 起草，人工核对数字）。
3. `README.md` 提到 `tools/compare.py`（**不存在**），并宣称 7 个"关键修复"
   含 `force_fresh_batch` 设计 —— 该设计已被连续 episode 截断 BPTT 取代。
4. `docs/03`、`docs/04`、`FIXES_SUMMARY.md`、`CRITICAL_FIXES.md` 四处记录有重叠
   且部分过期，需要收敛成一处。
5. **参数有两个来源**：`Params()` 的 dataclass 默认值 vs `cfg/tuned.json`。
   两者已经不一致（例：`ir_p` 默认 0.3，tuned 里 0.5；`coll_penalty` 25 vs 40；
   `timeout_penalty` 40 vs 60；`w_cross` 20 vs 40）。**跑实验必须显式 `--cfg`**，
   否则你以为在调 A 其实在跑 B。
6. 3→6→11→15 m 课程 + 速度-成功率曲线 + 穿越误差分布，还没在**当前代码**下
   跑出可信结果（需要多 3 个种子）。
7. **（已作废，2026-11-11 机器两次重启后改用 tmux + `tools/dg_variant.sh`）** 原 `tools/after_seeds.sh` 链式任务——
   ① 等 41 维 3 种子 DAgger（`runs/dg_s{0,1,2}`，15 轮）跑完；
   ② 用 41 维代码快照 `/tmp/drone41` 评估 → `runs/eval_seeds41.txt`
   （**41 维 checkpoint 不能用当前 42 维代码加载**；`/tmp` 重启会丢，届时用
   `*.bak_khat` 还原 41 维 env 再评）；
   ③ 跑 42 维（k_hat）3 种子 → `runs/dg42_s{0,1,2}`，评估 → `runs/eval_seeds42.txt`。
   日志 `runs/after_seeds.log`。42 维的预期：学生上限从 ~80% 升到 ~100%。
8. **k_hat 的真机可行性未验证**：估计器假设推力一阶滞后模型已知、阻力系数已知。
   真机上需要 M0 的推力曲线 + 阻力辨识；估计器本身 ~20 行，可在 SG2002 上跑。
9. **（2026-11-10 23:40）网络容量是 DAgger 的主瓶颈**（42 维，cfg/tuned，SEL_SEED）：
   第 6 轮 宽 192 = **77.7%**，宽 96 三种子 = 29% / 35% / 45%。
   关掉全部感知噪声与 σ_v，宽 192 学生反而 59%→54%（`tools/noiseabl.py`）⇒
   不是观测质量问题。学生穿门 e_u ±53 / e_v ±56 mm，自适应专家 ±1.3 / ±2.2 mm
   （`tools/crosserr.py`）。动作误差越近门越大：T 的 rmse 0.25（>6 m）→ 0.67（<0.3 m）
   （`tools/imitfloor.py`）。宽 384 INT8 ≈ 160 kB，SG2002 仍可跑。
   在跑：`runs/dg_k42h192_s0`、`dg_h256big_s0`、`dg_h384big_s0`（后两者每轮 1024 env、
   3000 拟合步、20 轮）、`dg_k42nw4_s0`（近门 ×4 采样权重）、`dg_k42_s0`（宽 96 对照）。
   **中断后用 `bash tools/dg_variant.sh NAME SEED "BC参数" "DAgger参数"` 重跑同一命令即可续训**
   （检测到 dataset.pt 自动走 `--resume`）。
   **后台启动一律用 `bash tools/launch.sh NAME SEED "BC参数" "DAgger参数"`（tmux）**——
   从 Windows 侧 `wsl -e bash -c` 里 `nohup ... &` / `setsid` 启动的进程会随 shell 退出被杀。
10. **近门加权有效**（`--near-weight 4`，门前 1.5 m 内样本采样权重 ×4，宽 96）：
    逐轮 SEL 0 / 2.9 / 3.3 / **38.1 / 73.8 / 86.3**%；同宽 96 不加权同轮 10.9 / 25.8 / 38.5%，
    宽 192 不加权同轮 16.8 / 37.5 / 59.2%。⇒ 近门数据占比是第二个瓶颈（与容量正交）。
11. **🎯 达到 95%（held-out）**（2026-11-11 00:25）：`runs/h192ft_r18.pt`
    （宽 192，42 维，cfg/tuned；BC→DAgger 15 轮 → 续 3 轮 `--near-weight 4 --envs 1024
    --iters 3000`）。**TEST_SEED=98765，n=1024，fresh start，完整 horizon**：
    **succ 0.955** / coll 0.045 / v_gate 1.81 m/s / margin +18.1 mm；
    分段 1.5-3: 0.873 · 3-6: 0.977 · 6-11: 0.990 · 11-15: 0.982。
    同条件特权专家 1.000。单种子。
    剩余失败几乎全部在 1.5–3 m 近距起点 ⇒ 分支 `runs/dg_h192near_s0`
    （`--band-mult 3 1 1 1`，近距段学生采样 ×3）在跑，第 19 轮 SEL 97.7%。
    宽 256 加大版（`dg_h256big_s0`，不加权）第 8 轮 SEL 96.9%。
    held-out：`h192near` 第 19 轮 **0.958**（1.5-3: 0.881）；`h256big` 第 8 轮 0.955（1.5-3: 0.875）。
    **近距失败画像**（`tools/failstart.py`，h192near r19，1.5–3 m，n=4096，succ 0.890）：
    随起点变近单调变差（1.5–1.75 m: 0.80 → 2.75–3 m: 0.96）；初始 yaw 误差 >16° 时 0.78
    （<12° 时 ≥0.93）；偏轴 >15° 时 0.84–0.86。与真实推力效率 k **无关**（0.87–0.90 平坦）
    ⇒ k_hat 生效。失败中 77% 是横向 |e_u|>25 mm，22% 是竖向。
    ⇒ 剩余难点是"离得近 + 起始偏航大"：修正距离不够。专家同样起点 100%，所以可学。
    **当前最佳：`runs/h192near_r22.pt`（实为第 23 轮）held-out（TEST_SEED，n=2048）
    succ 0.970** / coll 0.030 / v_gate 1.79 / margin +19.2 mm；
    分段 1.5-3: **0.947** · 3-6: 0.988 · 6-11: 0.988 · 11-15: 0.987。
    近距段从 0.873 → 0.947 来自 `--band-mult 3 1 1 1`（近距学生采样 ×3）。
    **一次性配方**（复现中：`runs/dg_rec192_s{1,2}`）：
    `bash tools/launch.sh rec192 SEED "--hidden 192" "--hidden 192 --rounds 20 --envs 1024
    --iters 3000 --max-data 8000000 --near-weight 4 --band-mult 3 1 1 1"`
12. **✅ 3 种子复现：held-out 0.973 ± 0.002**（2026-11-11 01:40，TEST_SEED=98765，
    每个 n=2048，cfg/tuned，fresh start，完整 horizon；`tools/eval_seeds.py`，原始输出
    `runs/eval_rec192.txt`）：

    | 模型 | 总 | 1.5-3 | 3-6 | 6-11 | 11-15 | margin |
    |---|---|---|---|---|---|---|
    | 种子 0 `runs/h192near_r22.pt`（第 23 轮，分支续训） | 0.970 | 0.947 | 0.988 | 0.988 | 0.987 | +19.2 |
    | 种子 1 `runs/rec192_s1_r7.pt`（配方从头，第 7 轮） | 0.973 | 0.902 | 0.985 | 0.989 | 0.989 | +17.9 |
    | 种子 2 `runs/rec192_s2_r8.pt`（配方从头，第 8 轮） | 0.975 | 0.938 | 0.980 | 0.975 | 0.976 | +17.7 |
    | 均值 ± std | **0.973 ± 0.002** | 0.929 ± 0.024 | 0.985 | 0.984 | 0.984 | |

    配方从头训练只需 **7–8 轮（约 30 分钟/种子，RTX 4060 Ti 上与其他任务共享）** 即可 >97%。
    近距段 1.5–3 m 仍是唯一 <95% 的分段，且种子间方差最大（0.90–0.95）。
    可视化：`python tools/collect_viz.py && python tools/build_report.py` → `runs/report.html`。
    3D 逐帧回放（2026-11-11）：`python tools/replay.py --n 24 --ckpt runs/h192near_r22.pt`
    → `runs/replay.json` → `python tools/build_replay.py` → `runs/replay.html`
    （单文件、three.js 已内联、双击即开）。轨迹是**真实策略的真实 rollout**：
    结局计数与 `train/bptt.evaluate` 逐位一致（`tools/check_replay.py` 断言，
    n=24/256 均 MATCH）。5 个视角（跟随/侧视/俯视/过门特写/机载），URL hash
    可定位到 `#ep=i&f=k&p=p`；门平面内的绿色投影用 `env._aperture` 同一支撑函数。

---

## 10. 变更纪律（写给下一个 AI）

- **有 git 了（2026-11-11 起）**。第一个提交 `baseline` 是部署前的完整工作树，
  之前的 `*.bak_*` 保留作历史参考，但新改动请用 git：
  `git add -p` / `git diff` / `git checkout -- x.py`。
  注意工作树里 `sim/`、`tools/` 是 **CRLF**，`deploy/`、`docs/`、`AGENTS.md` 是 **LF**；
  手动比对仍要 `diff -u --strip-trailing-cr`，否则整文件都算改动。
  `.venv/`、`runs/*/{dataset,last,best}.pt`、`deploy/*.h`、`deploy/golden_*` 已 gitignore。
- 改完 `sim/` 或 `train/`：先删 `__pycache__`，再跑
  `python -m tools.costcheck` 和 `python -m tools.costorder`，
  确认"成功 < 撞 < 超时"没被破坏，再看训练。
- 任何性能断言必须带：`cfg`、种子、horizon、`informed_p`、评测种子。
  缺一个就不可复现。
- 任何 <10 点的"提升"先当作噪声，用 `tools/seedspread.py` 的 3 种子重测。
- 不要为了"看起来好"而改评测协议（比如评测也用 informed_p）——
  那是把任务换掉，不是把策略做好。
