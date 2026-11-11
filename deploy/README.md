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
| 3 | **VIO / 速度估计** | obs[38:41] 是相对速度，仿真里加了 σ_v=0.05 噪声。真机拿不到就是 3–5 倍成功率损失 | 机载 VIO（MonoRace 思路），或先只用 o_b 差分 |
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
