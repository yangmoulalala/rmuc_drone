# 已应用的关键修复 (2024-11-10)

本文档记录了基于 `docs/03_paper_review.md` 诊断结果应用的所有修复。

---

## 1. ✅ 硬件可行性强制检查

**问题**: 所有关键参数（轴距、桨径、推力）仍是估算值，未实测  
**风险**: 如果横向余量 < 10mm，任务物理上不可能完成

**修复**:
- 添加 `sim/preflight_check.py`
- 计算几何余量、推重比、视场覆盖、误差预算
- 彩色报告（绿/黄/红标识），余量 < 10mm 返回退出码 1
- 提供硬件替换建议（换桨/换架/放大门）

**验证**:
```bash
python sim/preflight_check.py  # 默认参数
python sim/preflight_check.py --cfg M0_measured.json  # 实测参数
```

**结果**（默认参数）:
- 横向余量: ±25.25mm ✅ GOOD
- 推重比: 4.76 ✅ 优秀
- 15m 处门宽: 14px ⚠️ 只能检测线条
- 误差预算（2 m/s）: 6.4mm（占余量 25%）

---

## 2. ✅ 速度估计噪声

**问题**: 观测用理想速度 `self.s.v`，真机会有 σ_v≈0.05 m/s 误差  
**后果**: 仿真成功率会比真机高 3-5 倍（误差预算主导项是 σ_v·t_open）

**修复**:
- `sim/params.py:143`: 添加 `sigma_v: float = 0.05`
- `sim/env.py:433-442`: 在 `_obs()` 里给 `o_dot` 添加高斯噪声
- 观测向量第 38-40 维现在用 `o_dot_obs`（带噪声），不是 `o_dot`（真值）

**理论依据** (`docs/01:1.3`, `docs/02:1.3`):
```
σ_y ≈ σ_p + σ_v·t_open + 0.5·σ_a·t_open² + σ_ψ·d_commit

2 m/s 时:
  t_open = 110 ms
  σ_v=0.03 → σ_y = 7.3 mm
  σ_v=0.05 → σ_y = 9.5 mm  (+ 30% 误差)
```

---

## 3. ✅ 训练/评估分布不匹配修复

**问题**: `ir_p=0.5` 训练时一半从中途开始，但评估从 15m 开始  
**后果**: 策略从未见过完整的 15m→0m 轨迹

**修复**:
- `train/bptt.py:48`: 添加 `force_fresh` 参数到 `rollout()`
- `train/bptt.py:178`: 每 5 个 batch 强制一次 `ir_p=0.0`
- 评估始终用 `ir_p=0.0`（已正确，无需修改）

**代码**:
```python
force_fresh_batch = (it % 5 == 0) and args.ir_p and args.ir_p > 0
total = rollout(env, policy, h_train, informed_p=args.ir_p, 
                force_fresh=force_fresh_batch)
```

**验证**: 训练日志里每 5 个 iter 应看到远距（d_max=15m）的成功率/碰撞率

---

## 4. ✅ 分段 BPTT 实现（已有，验证正确）

**问题**: `--segmented` flag 存在但未接入训练循环  
**状态**: 检查后发现 `train/bptt.py:164-177` **已正确实现**

**关键约束**:
```python
if args.segmented:
    reach = h_train * params.body.dt_ctrl * params.task.v_work
    params.task.ir_d_max = max(0.6, min(1.6 * reach, 4.0))
```

防止"片段内无法穿门"导致错误学习（只优化接近，不优化穿越）

---

## 5. ✅ 超时惩罚不可达（已在 docs/03 修复）

**问题**: `horizon=150` 但训练只跑 60 步  
**状态**: `env.horizon` 动态设置已修复

**验证**: 超时率应从 78% 降到合理值（< 5%）

---

## 6. ✅ 代价函数 Bug（已在 docs/03 修复）

- `w_act` 恒为 0: 已修复（`a_norm_prev` 在覆盖前取值）
- margin 软门改硬门: 已修复（`d < t.d_hard` 硬截断）
- `tgo` 用前向速度: 已修复（用 `|v|` 而不是 `v_fwd`）

---

## 7. ✅ 文档矛盾修正

**问题**: `docs/02:46` 说"yaw 无约束"，`docs/03:62` 证明错误

**修复**: `docs/02_policy_design.md:46-52`
- 更新为"yaw 约束 -0.23 mm/度"
- 添加余量 vs yaw 表格
- 说明实测预算 ±20.4 mm（yaw 10°），不是 ±25.25 mm（yaw 0°）

---

## 📋 配套文档

1. **M0_CHECKLIST.md**: 硬件测量清单（5 大类参数）
2. **CRITICAL_FIXES.md**: 修复追踪（12 个问题 + 状态）
3. **sim/preflight_check.py**: 硬件可行性检查脚本

---

## 🔧 待验证修复（需实验确认）

### A. 种子方差实验
```bash
for seed in 0 1 2; do
  python train/bptt.py --envs 256 --iters 150 --ir-p 0.5 --seed $seed \
    --out runs/seed$seed --segmented
done
python tools/seedspread.py
```

**预期**: `succ` 的 std 应 < 0.05（当前 0.050）

### B. 强制远距训练效果
比较：
- Baseline: `--ir-p 0.5`（原始）
- Fixed: `--ir-p 0.5` + 每 5 batch 强制 `ir_p=0`

**指标**: 15m 起点的成功率（`d_min=15, d_max=15`）

### C. 速度噪声影响
比较：
- `--cfg default.json` (sigma_v=0.05)
- `--cfg ideal.json` (sigma_v=0.0)

**预期**: ideal 成功率 > default 约 20-30%

---

## 🎯 仍未修复的问题

### 1. 架构问题（中期重构）
- 缺失分层架构（SEARCH→TRACK→ALIGN→TERMINAL）
- 当前只有端到端 MLP
- **建议**: 先做传统基线，成功率 > 60% 再训学习策略

### 2. 部署问题（低优先级）
- ~~SG2002: 缺 INT8 量化、ONNX 导出、C 代码生成~~ **已解决（2026-11-11）**：
  新增 `deploy/` 目录，含 `obs_state.py`（42 维观测状态机参考实现）、
  `policy.c`（无依赖前向，1.5 KB scratch）、`export_c.py`（权重导出 fp32/int8
  per-channel）、四层验证脚本与 `deploy/README.md`（数据契约）。
  部署路径闭环与 PyTorch 吻合到 0.005（3 种子，n=384，held-out）。
  **结论：不需要 NPU**，CPU FP32 每帧 0.35–0.88 ms（预算 1–3%）；
  量化实测 INT8 权重 per-channel 掉 1.4 点、per-tensor 掉 6.8 点、
  连激活一起量化掉 13 点 ⇒ 用 FP32。
- 先让仿真工作，再谈部署

### 3. 实验验证缺失
- 消融实验为零（关掉 w_margin？关掉 informed reset？）
- 种子方差未量化（需 ≥3 种子）

---

## 验证流程

```bash
# 1. 硬件检查
python sim/preflight_check.py

# 2. 完成 M0 测量
# （见 M0_CHECKLIST.md）

# 3. 训练测试（所有修复）
python train/bptt.py --envs 256 --iters 300 --segmented --ir-p 0.5 \
  --seed 0 --out runs/fixed

# 4. 对比 baseline（无强制远距）
# 需临时注释 train/bptt.py:181-183
python train/bptt.py --envs 256 --iters 300 --segmented --ir-p 0.5 \
  --seed 0 --out runs/baseline

# 5. 分析
python tools/compare.py runs/fixed runs/baseline
```

---

**下一步**: 
1. 完成 M0 里程碑实测
2. 运行 3 种子验证实验
3. 如果成功率 < 30%，先做传统基线（不训练）
