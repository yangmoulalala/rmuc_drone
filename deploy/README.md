# 部署（SG2002 / RV1103）—— 数据契约与验证

> 状态：**代码已可运行并实测通过**，未上真机。`docs/04_fixes_applied.md` 里那句
> "SG2002: 缺 INT8 量化、ONNX 导出、C 代码生成" 已经被这一目录补上。
> 所有数字都可复现，命令在本文件末尾。

---

## 0. 结论先说

| 问题 | 答案 |
|---|---|
| 模型多大 | **46 168 参数**（45 696 权重 + 84 归一化常量），INT8 权重 44.6 KiB，整个 blob ≈ 48 KiB |
| 一帧多少算力 | **45 696 MAC / 91 392 FLOP** |
| 需要多少算力 | 30 Hz 下 **1.37 MMAC/s = 占 1 TOPS 的 0.0003%** |
| C906 上跑多久 | 实测 x86 17.6 µs/帧 → **C906 保守估 0.35–0.88 ms/帧（预算的 1–3%）** |
| 要不要 NPU | **不要**。走 TPU-MLIR/RKNN 换来的 0.1 ms 不值得一套工具链；CPU FP32 就够 |
| 真正的瓶颈 | **视觉前端 7–15 ms/帧**（占预算 70–90%），策略 1–3% |

**量化实测**（held-out，n=1024，完整 horizon）：

| 配置 | 成功率 |
|---|---|
| FP32 | **0.979** |
| INT8 权重（per-channel） | 0.965 ← 可接受 |
| INT8 权重（per-tensor） | 0.911 |
| INT8 权重 + INT8 激活 | 0.847 ← **别做** |

所以在 25 mm 横向余量面前，**用 FP32**。真要用 INT8 也只是权重（`--int8` 已经按
per-channel 生成），激活必须留在浮点。

---

## 1. 输入：42 维观测逐通道契约

**全部是 yaw-invariant 的**（没有磁力计，禁止任何世界系坐标）。下标必须与
`sim/env.py` 的 docstring 一致，`deploy/test_conventions.py` 逐条实测校验。

| idx | 名称 | 单位 / 量程 | 物理含义 | 机载来源 |
|---|---|---|---|---|
| 0-2 | `g_b` | 单位向量 | 机体系重力方向。平飞为 `[0,0,-1]`，`g_b[2]>0` = 倒飞 | IMU 姿态 |
| 3-5 | `w` | rad/s ÷10，钳 ±1.5 | 机体系角速率（x=滚,y=俯,y=偏）。**不做姿态估计，直接给原始 w** | IMU 陀螺 |
| 6-7 | `uv` | 归一化 [-1,1]，右+/上+ | 门中心像素。`u=2·px_x/W−1`，`v=1−2·px_y/H` | 前端质心 |
| 8 | `valid` | 0/1 | 本帧有检测 | 前端 |
| 9 | `log_r` | log(m)，钳 [log0.2, log30] | 表观尺度反推距离，`z=f·W_门/√面积` | 前端 |
| 10 | `aspect` | −1 | 表观宽/高 − 1，正面=0 | 前端四边 |
| 11-13 | `n_b` | 单位向量 | 门法向（机体系）。`mode==0` 时置 0。**朝向门是 −n_b**，正对时 `n_b[0]<0` | 前端 PnP |
| 14 | `mode` | 0/1 | 1=四边拟合成功（有法向），0=只有色斑 | 前端 |
| 15-16 | `uv_prev` | 同 `uv` | **上一帧**中心（丢帧时 ZOH） | 历史 |
| 17 | `dlogr` | 无量纲 | 1 帧 `log_r` 变化 | 历史 |
| 18 | `age` | ÷5 | 距上次有效检测的帧数（钳 5） | 历史 |
| 19-34 | `a_hist` | 归一化动作 | **最近 4 帧动作，最旧在前**，每帧 4 维 | 自身下发历史 |
| 35-37 | `o_b` | 米，钳 ±30 | **相机→门** 的机体系向量（逆投影，免疫 12° 安装倾角） | 前端+历史 |
| 38-40 | `o_dot` | m/s，钳 ±15 | `o_b` 的一帧差分，**α=0.4 低通** | 微分 |
| 41 | `k_hat−1` | 无 | 在线推力效率 `k=gain·m_nom/m_true`，0=标称 | IMU 比对 |

### 1.1 三个必须照抄的细节（抄错不会崩，只会撞）

1. **`o_b` 必须用逆投影，不能 `uv × range`。** 相机上仰 12°，`uv` 里有个常量偏移，
   乘上距离会凭空造出 `tan12° × range = 0.21 m/米` 的竖直误差——比整个门还大。
   正解：`像素 → 归一化 → 单位射线(相机系) → R_bc → ×z_est`。
   参数：`kx = W/(2f) = 0.8541`，`ky = H/(2f) = 0.4804`（`W=2560,H=1440,f=1498.69`）。
2. **`o_dot` 的低通状态存的是「未钳位」的值**，观测里那个才是钳过的。
   先钳再存会让滤波器慢慢漂。
3. **首帧 `prev_uv/prev_logr` 用当帧原始输出，不管它是否 valid。**
   这是 `env.reset()` 的真实行为，`test_obs.py` 抓出过一次：我原先在首帧丢检测时
   退回 `log(30)`，`o_b` 直接顶到 30 m 钳位，策略看到 30 米外的门。

### 1.2 落地状态机

`deploy/obs_state.py` 的 `ObsAssembler` 就是这段的参考实现（~120 行 numpy）：

```python
asm = ObsAssembler()          # 与 cfg/tuned 对齐
obs = asm.frame(g_b, w, uv, valid, quad_ok, z_est, aspect, n_b, k_hat)
act = policy_forward(obs)     # deploy/policy.c
asm.push_action(act)          # 下一帧的 a_hist 末尾
```

`push_action` 的顺序不能反：`a_hist` 里放的是**已经发下去**的动作，这是策略看见
55 ms 指令保持/执行延迟的唯一通道。

---

## 2. 输出：4 维 → Betaflight

```
a = policy_forward(obs)                 # 4 维，全 tanh，∈[-1,1]
T  = (a[0]·0.5 + 0.5) · max_thrust      # N，max_thrust = 2.8
ω  = a[1:4] · max_rate                  # rad/s，max_rate = 10.0
```

- **BF 保留 8 kHz 内环 PID**，我们只以 **250 Hz** 下发 `[T,ωx,ωy,ωz]`
  （`MSP_SET_RAW_RC`）。控制律 **30 Hz**（相机帧），零阶保持。
- 饱和：`T ∈ [0, 2.8]`，`ω ∈ [−10, 10] rad/s`（`policy.c` 里没钳，交给 BF）。
- 还需实测两条映射才能闭环：
  1. `throttle = f_inv(T)` —— 台架推力曲线反解（`sim/params.py` 的 `max_thrust`
     等 5 个数全是 **TODO 占位**）
  2. BF 的 `rc_rate / super_rate` → `ω` 的映射
- `k_hat` 估计器（obs[41]）约 20 行，在 IMU 上跑（`sim/env.py:_update_k_hat`）：
  `k_obs = (比力·zb − 阻力项) / (T/m_nom)`，EMA α=0.15，钳 [0.7,1.4]，`f_nom>2 m/s²` 才更新。
  它假设推力一阶滞后模型和阻力系数已知——**真机上要先辨识**，否则这一维会喂错数。

---

## 3. 什么时候能用策略、什么时候不用

架构是**两级**（`docs/01_framework.md`）：远距传统视觉 + 纯追踪，近距学习策略。

- 15 m 处门只有 **7 处理像素 / 14 传感器像素**，给不出法向 → 只能色斑质心。
- 交接点 **2–3 m**：门宽 ~35–52 处理像素，`quad_ok` 可靠（阈值 15 处理像素 = 30 传感器像素）。
- 策略的 `mode` 通道就是让网络知道"现在给的是 blob 还是 quad"。

实测的标称切换距离（`deploy/test_conventions.py` 打印）：

| 距离 | 处理像素 | 模式 |
|---|---|---|
| 15 m | 7.0 | blob |
| 6 m | 17.5 | quad |
| 3 m | 35.0 | quad |
| 2 m | 52.5 | quad |

---

### 3.1 相机安装角（pitch）到底怎么处理 —— 两个不同的问题

代码里只有一个数：`cam.tilt_deg = 12.0`，意思是**光轴相对机体 x 轴向上抬 12°**。
它只在**一个地方**被用到——把像素射线反投影成机体系的 `o_b`：

```
sim/camera.py: rotation_matrices(tilt_deg)  -> R_bc (camera -> body)
sim/env.py:    ray_c = [u*kx, -v*ky, 1] 归一化
               o_b   = z_est * (R_bc @ ray_c)          # obs[35:38]
```

`uv` / `log_r` / `aspect`（obs 6–10）**留在相机系**，不经过 `R_bc`。
`g_b`（obs 0–2）来自 IMU，与相机无关。

**为什么必须这么算**：朴素做法 `o_b = uv * range` 会凭空造出
`tan(12°) = 0.213 m/m` 的竖直偏差（3 m 处 0.64 m，比整个门还宽）。
这个 bug 犯过一次（`tools/vis.py`）。

**两个必须分开的问题**（实测 `deploy/test_pitch_decoupled.py`，cfg/tuned，
TEST_SEED=98765，n=256，fresh start，完整 horizon）：

| 情况 | 含义 | 成功率 | 结论 |
|---|---|---|---|
| **Q1 装歪了，且按真实角重标定** | 相机真的在 6°，前端也用 6° | **0.840** | 掉 14 点 |
| **Q1 装歪了，且按真实角重标定** | 相机真的在 0°，前端也用 0° | **0.055** | 崩 |
| **Q2 装了 12°，前端却以为 6°** | 标定错 | **0.977** | **不掉点** |
| **Q2 装了 12°，前端却以为 10°** | 标定错 | **0.992** | 甚至更好 |

**Q2 为什么免费**（`deploy/test_pitch_mechanism.py` 实测）：设真实
`R_true`、假定 `R_assumed`，则
`o_b_hat = (z_est/|v_b|) · (R_assumed R_trueᵀ) v_b`。
`R_assumed R_trueᵀ` 是**绕机体 Y 轴**转 `Δ = 假定−真实` 的纯旋转
（`R_bc` 的第 2、3 列在机体 x–z 平面内转，第 1 列不变）。所以

- 模长不变（`z_est` 是距离代理，不是增益误差）
- **方向整体转 Δ** ⇒ 横向偏差 `= range · sin(Δ)`，
  **随距离线性缩小，到门口归零**

实测角度误差在 0.0–16 m 全段恒定 **5.90–6.00°**（理论值 6.0°），
横向偏差 0.03 m @0.5 m → 1.09 m @12 m。**收敛任务的终点没变，所以几乎免费。**

**Q1 为什么致命**（`deploy/test_pitch_anatomy.py` 实测）：

| 真实安装角 | 成功 | 撞框 | 超时 | 最后 1 m 检测率 | 最后 1 m 四边拟合率 |
|---|---|---|---|---|---|
| 12° | 1.000 | 0.051 | 0.000 | 0.867 | 0.623 |
| 8° | 0.988 | 0.172 | 0.000 | 0.814 | 0.572 |
| 4° | 0.797 | 0.723 | 0.000 | 0.731 | 0.540 |
| 0° | 0.148 | **0.973** | 0.004 | 0.652 | 0.485 |

⇒ 失败是**撞框**（0.973），不是超时。上仰角的用途是：高速接近时机头低头，
上仰让门留在画面上部。拿掉它，门从画面上缘跑掉，**正需要精度的那 1 m
检测率从 0.867 掉到 0.652**，于是撞。
非对称——**过度上仰（18–20°）只掉 4–8 点，欠仰（≤8°）才是灾难**。

**结论（部署要做的）**：
1. **安装角必须实测**（比"标定准"更重要）。倾向多仰，不要少仰。
2. 标定误差 ±6° 以内不用管。
3. 真机上装好之后，用 `test_pitch_anatomy.py` 的方法复核"最后 1 m 的
   `blob_ok` 是否 ≥0.85"，这是比"看起来能拍到门"硬得多的指标。

---

### 3.2 需要提供飞机速度吗？—— 不需要，但要提供 `o_dot`

**结论先给**：不需要 VIO / 光流 / EKF / 任何外部速度估计。
只用 **IMU + 前置摄像头** 就够，因为 `o_dot` 不是"测出来的速度"，
而是 **`o_b` 的一帧差分**。

**实测（`deploy/test_odot_ablation.py`，3 种子，n=256/段，cfg/tuned）**：

| o_dot 喂什么 | 1.5-3 | 3-6 | 6-11 | 11-15 | 均值 |
|---|---|---|---|---|---|
| 正常（仿真原样） | 0.923 | 0.986 | 0.983 | 0.987 | **0.970** |
| **置零** | 0.365 | 0.324 | 0.301 | 0.322 | **0.328** |
| 换真值速度（oracle） | 0.908 | 0.977 | 0.979 | 0.982 | **0.961** |

两个结论：

1. **`o_dot` 是关键维度**：置零掉 64 点。**不能省**。
2. **但策略不需要速度的物理真值**：喂 oracle 真速度（0.961）反而比仿真
   自带的 `o_dot`（0.970）**略低**。它要的是"一个反映相对运动的信号"，
   不是标定准确的速度。

**所以真机怎么做**（照抄 `deploy/obs_state.py` 即可）：

```
o_b(k)  = z_est(k) * R_bc @ normalize(u*kx, -v*ky, 1)      # 摄像头 + 安装角
o_dot_state = 0.6 * o_dot_state + 0.4 * (o_b - o_b_prev)/dt   # α=0.4 低通
obs[38:41]  = clip(o_dot_state, -15, +15)                     # 只钳观测, 不钳状态
```

三个坑（抄错不会崩，只会撞）：
- `dt = 1/30`，差分**放大 30 倍**舍入 ⇒ 用 **float32**，别用 double（差 6e-5）。
- 滤波器状态存**未钳位**的值，只有喂给观测的那 3 维钳 ±15。
- `o_b_prev` 只在**有检测**时更新；丢帧时保持（ZOH）。首帧 `o_dot = 0`。

**`o_dot` 不是好速度估计**，别拿它当速度用：
与真实机体系速度相关性仅 **r ≈ −0.07**（`deploy/test_velocity.py`）。
原因是 `o_b` 的模长是**相机深度**（`z_est`），不是真实斜距；射线方向一变，
模长跟着变，所以 `d(o_b)/dt` 还混着尺度变化，不满足
`d(o_b)/dt = -v_body - ω×o_b`（`deploy/test_velocity_identity.py` 实测残差 3.9 m/s）。
**这不影响可用性**——策略就是在这个信号上训练出来的，一致性比物理正确性重要。

> 曾错误地以为"需要 VIO"。错的。已由 `test_odot_ablation.py` 与
> `test_velocity*.py` 三组实验否证，本节即为更正。

---

## 4. 验证链（四层，全部可跑）

| 层 | 命令 | 验收 |
|---|---|---|
| 1. 观测拼装 | `python -m deploy.test_obs` | 与 `env._obs()` 逐位比，max diff < 2e-4 |
| 2. C 前向 | `bash deploy/test_c.sh` | C vs PyTorch max\|err\| < 1e-5（fp32 与 int8 各一次） |
| 3. 精确性 | `python -m deploy.test_exact` | 前向 6e-7、观测 6e-5 |
| 4. 闭环 | `python -m deploy.test_closed_loop --n 384` | 部署路径 vs PyTorch 差 < 1 点 |
| 附. 约定 | `python -m deploy.test_conventions` | 符号/单位断言全过 |

**实测结果**（3 种子 1234/98765/4242，n=384，cfg/tuned，fresh start，完整 horizon）：

| | 1.5-3 | 3-6 | 6-11 | 11-15 | 均值 |
|---|---|---|---|---|---|
| PyTorch | 0.897 | 0.983 | 0.987 | 0.990 | 0.964 |
| **部署路径** | 0.905 | 0.987 | 0.994 | 0.989 | **0.969** |

差 **+0.005**，在 ±5 点的种子噪声内 ⇒ 移植无损。

> 中间踩过的两个坑，都会给出错误结论，记在这里：
> 1. 对比时让部署路径**重启到期 env 再飞一次**，而 PyTorch 只给一次机会，
>    `success>0` 变成"多次里成功过一次"，近距段虚高 **+10 点**。
> 2. 以为 `sigma_v` 是差距来源。A/B 之后 sv=0.05 和 sv=0 都是 0.995 ⇒ 不是。
>    **单次运行不能证明 <10 点的差异。**

---

## 5. 上机前还差的（按阻塞程度排序）

| # | 事项 | 为什么阻塞 | 怎么做 |
|---|---|---|---|
| 1 | **5 个平台实测数** | `mass/thrust/thickness/delay/推力曲线` 全是 TODO 占位。它们没出来之前，"仿真成功率→真机成功率"的换算是假的 | `sim/preflight_check.py --cfg M0_measured.json` |
| 2 | **推力曲线反解 + rate 映射** | 没有 `f_inv(T)` 和 `rc_rate→ω`，输出的 4 维无法变成 RC 值 | 台架 + BF 配置 |
| 3 | ~~**VIO / 速度估计**~~ **不需要** | 实测：`o_dot` 置零 → 成功率 0.970→0.328，**它是必需的**；但它**不需要 VIO**。`o_dot` 就是 `o_b` 的一帧差分，而 `o_b` 由「像素质心 + 尺度反推的深度」构成，摄像头 + 陀螺仪足够。详见 §3.1 | ~~机载 VIO~~ 按 §3.1 抄 `o_dot` 状态机（α=0.4 低通 + 钳 ±15） |
| 4 | **k_hat 辨识** | 假设推力滞后/阻力已知；错标定会让 obs[41] 系统性偏 | M0 推力台架 |
| 5 | **前端耗时** | 7–15 ms/帧是真正的预算消耗者 | ISP 缩放免费用；色斑用 U/V 单平面；近距才做四边拟合（MonoRace 自适应裁剪） |
| 6 | **影子模式** | 第一次上机不应直接接管 | 与传统制导并行，只记录不执行，离线 diff 两路指令 |

---

## 6. 命令

```bash
# 导出 C（fp32 或 int8 per-channel）
python -m deploy.export_c --ckpt runs/rec192_s1_r7.pt --out deploy/policy_fp32.h
python -m deploy.export_c --ckpt runs/rec192_s1_r7.pt --int8 --out deploy/policy_int8.h

# 验证
bash deploy/test_c.sh                       # C vs PyTorch
python -m deploy.test_obs                   # 42 维拼装
python -m deploy.test_exact                 # 精确性汇总
python -m deploy.test_conventions           # 符号/单位
python -m deploy.test_closed_loop --n 384   # 闭环
python -m deploy.test_ab                    # 3 种子 A/B

# 这两个问题是部署契约的核心，改动前先跑
python -m deploy.test_odot_ablation         # o_dot 是否必需（置零/oracle 对照）
python -m deploy.test_pitch_decoupled       # 安装角：物理变更 vs 标定错
python -m deploy.test_pitch_mechanism       # 上述现象的机制
python -m deploy.test_pitch_anatomy         # 失败解剖：撞框 vs 超时、何时丢门
```

`deploy/policy.h` 是生成物（`test_c.sh` 会覆盖成当前正在测的那个变体），
`.npz / .txt` 是 golden 向量，都不要手改。真正要进固件的是
`export_c.py` 生成的 header + `policy.c`。

C 侧接口（`deploy/policy.c`，无依赖、无动态分配、1.5 KB scratch）：

```c
void policy_forward(const float *obs, float *act);
void policy_to_command(const float *act, float max_thrust, float max_rate,
                       float *T, float *wx, float *wy, float *wz);
```
