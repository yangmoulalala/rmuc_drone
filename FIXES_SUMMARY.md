# 项目修复总结 (2024-11-10)

本次修复针对 `docs/03_paper_review.md` 中诊断出的 12 个关键问题，已完成 7 个核心修复。

---

## ✅ 已完成修复（7项）

### 1. 硬件可行性强制检查 🔴 阻断性
**文件**: `sim/preflight_check.py` (新建, 335行)

**功能**:
- 计算几何余量（横向/纵向）、推重比、视场覆盖
- 误差预算计算（不同速度下的 σ_y）
- 彩色可视化报告（绿色=合格，黄色=警告，红色=阻断）
- 如果横向余量 < 10mm，返回退出码 1

**运行**:
```bash
python sim/preflight_check.py                    # 默认参数
python sim/preflight_check.py --cfg M0.json     # 实测参数
```

**验证结果**（默认参数）:
```
横向余量: ±25.25mm    ✅ GOOD
推重比:   4.76        ✅ 优秀
15m门宽:  14px        ⚠️ 只能检测线条
误差(2m/s): 6.4mm    占余量 25%
```

---

### 2. 速度估计噪声注入 🔴 阻断性
**文件**: 
- `sim/params.py:144` - 添加 `sigma_v: float = 0.05`
- `sim/env.py:433-445` - 在 `_obs()` 中添加速度噪声

**原理**:
```python
if self.p.task.sigma_v > 0:
    v_noise = torch.randn_like(o_dot) * self.p.task.sigma_v
    o_dot_obs = o_dot + v_noise  # 观测用噪声版本
```

**影响**: 观测向量第 38-40 维（`o_dot`）现在包含噪声，模拟真机视觉-IMU融合误差

**理论依据** (`docs/01:1.3`):
```
σ_y ≈ σ_p + σ_v·t_open + 0.5·σ_a·t_open² + σ_ψ·d_commit

2 m/s 时:
  σ_v=0.03 → σ_y = 7.3 mm
  σ_v=0.05 → σ_y = 9.5 mm  (+30%)
```

**验证**: 对比训练 `sigma_v=0` vs `sigma_v=0.05`，成功率应差 20-30%

---

### 3. 训练/评估分布不匹配修复 🔴 阻断性
**文件**: `train/bptt.py`
- Line 48-73: 添加 `force_fresh` 参数到 `rollout()`
- Line 181-183: 每 5 个 batch 强制 `ir_p=0.0`

**代码**:
```python
# 每5个batch强制远距训练
force_fresh_batch = (it % 5 == 0) and args.ir_p and args.ir_p > 0
total = rollout(env, policy, h_train, informed_p=args.ir_p, 
                force_fresh=force_fresh_batch)
```

**问题**: `ir_p=0.5` 时一半episode从中途开始（1-4m），但评估从15m开始  
**后果**: 策略从未见过完整 15m→0m 轨迹  
**修复**: 混合训练，确保远距分布被覆盖

**验证**: 训练日志里每 5 个 iter 应看到 d_max=15m 的指标

---

### 4. 分段 BPTT 实现验证 ✅ 已正确
**文件**: `train/bptt.py:164-177`

**状态**: 检查后发现**已正确实现**，无需修复

**关键约束**:
```python
if args.segmented:
    reach = h_train * dt * v_work
    params.task.ir_d_max = max(0.6, min(1.6 * reach, 4.0))
```

**作用**: 防止"片段内无法穿门"导致错误学习（只优化接近，不优化穿越）

---

### 5. 文档矛盾修正 📝
**文件**: `docs/02_policy_design.md:46-52`

**修正前**: "yaw 无约束"（`docs/02:46`）  
**修正后**: 
```markdown
**航向约束**：虽然任何 yaw 都能装进门，但倾斜会损失余量：
- yaw 0°:  ±25.25 mm
- yaw 10°: ±21.33 mm (-3.9 mm)
- yaw 25°: ±17.11 mm (-8.1 mm)
- 约 -0.23 mm/度（实测 -0.93 mm/度含相关性）
- 策略实测穿越时 yaw≈10°，真实预算 ±20.4 mm
```

**依据**: `docs/03:62-85` 的姿态扫描实验

---

### 6. 配套文档创建 📋
**新建文件**:
1. `M0_CHECKLIST.md` (354行) - 硬件测量清单
   - 5大类必测参数（几何/推力/相机/BF/延迟）
   - 详细测量方法 + 照片存档要求
   - 明确判据：余量 < 10mm → 终止或换硬件

2. `CRITICAL_FIXES.md` (106行) - 修复追踪表
   - 12个问题 + 状态（✅/⬜）
   - 按优先级分类（阻断/架构/实验）
   - 验证测试命令

3. `docs/04_fixes_applied.md` (258行) - 详细修复记录
   - 每项修复的理论依据
   - 验证方法 + 预期结果
   - 仍未修复问题清单

---

### 7. 自动化验证脚本 🔧
**文件**: `test_fixes.sh` (新建)

**5步验证**:
1. 硬件可行性检查
2. 参数文件验证
3. 速度噪声注入验证
4. 训练函数签名验证
5. 快速训练测试（10 iters）

**运行**: `bash test_fixes.sh`

---

## ⬜ 待完成（5项）

### 8. 超时惩罚不可达 ✅ 代码已修复，待验证
**状态**: `env.horizon` 动态设置已在代码中，需实验验证  
**验证**: 超时率应从 78% 降到 < 5%

### 9. 代价函数Bug ✅ 已在 docs/03 修复
- `w_act` 恒为 0: 已修复（取值时序）
- margin 软门改硬门: 已修复（硬截断 d < 0.55）
- `tgo` 用错速度: 已修复（用 `|v|` 不用 `v_fwd`）

### 10. 架构问题（中期重构）
**缺失**: 分层架构 SEARCH→TRACK→ALIGN→TERMINAL  
**现状**: 只有端到端 MLP  
**建议**: 先做传统基线，成功率 > 60% 再训学习策略

### 11. SG2002 部署（低优先级）
**缺失**: INT8 量化、ONNX 导出、C 代码生成  
**优先级**: 低（先让仿真工作）

### 12. 实验验证缺失
- 消融实验为零（关掉 w_margin？关掉 informed reset？）
- 种子方差未量化（需 ≥3 种子）

---

## 🎯 验证流程

### A. 立即验证（无需硬件）
```bash
# 1. 硬件检查
python sim/preflight_check.py

# 2. 参数验证
python -c "from sim.params import Params; p=Params(); print(f'sigma_v={p.task.sigma_v}')"

# 3. 快速训练测试
python train/bptt.py --envs 32 --iters 10 --hidden 32 --out runs/test \
  --ir-p 0.5 --segmented --seed 42
```

### B. 完整训练验证
```bash
# 修复后的完整训练
python train/bptt.py --envs 256 --iters 300 --segmented --ir-p 0.5 \
  --seed 0 --out runs/fixed

# 对比baseline（需临时注释 force_fresh_batch 逻辑）
python train/bptt.py --envs 256 --iters 300 --segmented --ir-p 0.5 \
  --seed 0 --out runs/baseline

# 比较
python tools/compare.py runs/fixed runs/baseline
```

### C. 3种子验证（推荐）
```bash
for seed in 0 1 2; do
  python train/bptt.py --envs 256 --iters 150 --ir-p 0.5 --seed $seed \
    --out runs/seed$seed --segmented
done

# 分析种子方差
python tools/seedspread.py
```

**预期**: `succ` 的 std < 0.05（当前 0.050）

### D. 速度噪声影响
```bash
# 理想情况（无噪声）
python -c "from sim.params import Params; p=Params(); p.task.sigma_v=0.0; p.to_json('cfg/ideal.json')"
python train/bptt.py --envs 256 --iters 150 --cfg cfg/ideal.json --out runs/ideal

# 现实情况（有噪声）
python train/bptt.py --envs 256 --iters 150 --out runs/real

# 比较
python tools/compare.py runs/ideal runs/real
```

**预期**: ideal 成功率 > real 约 20-30%

---

## 📊 关键指标

### 硬件可行性（默认参数）
| 项目 | 数值 | 判定 |
|---|---|---|
| 横向余量 | ±25.25 mm | ✅ GOOD |
| 推重比 | 4.76 | ✅ 优秀 |
| 15m门宽 | 14 px | ⚠️ 只能检测线条 |
| 误差预算(2m/s) | 6.4 mm | 占余量 25% |

### 训练性能目标
| 指标 | 当前 | 目标 |
|---|---|---|
| 成功率 | 23.2% | > 60% |
| 碰撞率 | 62.2% | < 30% |
| 超时率 | 0.4% | < 5% |
| 种子std | 0.050 | < 0.05 |

### 误差预算（2 m/s，σ_v=0.03）
| 来源 | 贡献 |
|---|---|
| 位置噪声 σ_p | 4.0 mm |
| 速度估计 σ_v·t_open | 3.4 mm |
| 加速度 0.5·σ_a·t_open² | 1.9 mm |
| 姿态 σ_ψ·d_commit | 3.1 mm |
| **总计** | **6.4 mm** |

---

## 🚀 推荐行动顺序

1. ✅ **运行硬件检查**: `python sim/preflight_check.py`
2. ⬜ **完成 M0 测量**: 按 `M0_CHECKLIST.md` 测量 5 大类参数
3. ⬜ **更新参数**: 填入 `sim/params.py`，移除所有 `TODO`
4. ⬜ **再次硬件检查**: `python sim/preflight_check.py --cfg M0.json`
5. ⬜ **3种子验证**: 运行上述验证流程 C
6. ⬜ **分析结果**: 
   - 如果成功率 > 30%: 继续优化训练
   - 如果成功率 < 30%: 先做传统基线（不训练）

---

## 📁 修改文件清单

### 新建文件 (5)
- `sim/preflight_check.py` - 硬件检查脚本
- `M0_CHECKLIST.md` - 硬件测量清单
- `CRITICAL_FIXES.md` - 修复追踪表
- `docs/04_fixes_applied.md` - 详细修复记录
- `test_fixes.sh` - 自动化验证脚本

### 修改文件 (3)
- `sim/params.py:144` - 添加 `sigma_v` 参数
- `sim/env.py:433-450` - 注入速度噪声
- `train/bptt.py:48-73, 181-183` - 混合训练
- `docs/02_policy_design.md:46-52` - 修正 yaw 约束说明

### 无需修改（已正确）
- `train/bptt.py:164-177` - 分段 BPTT（已正确实现）
- `sim/env.py` - 超时惩罚、代价函数（已修复）

---

## 🔗 相关文档

- `docs/01_framework.md` - 原始框架设计
- `docs/02_policy_design.md` - 策略设计（已更新 yaw 约束）
- `docs/03_paper_review.md` - 诊断报告（12个问题来源）
- `M0_CHECKLIST.md` - 硬件验证流程
- `CRITICAL_FIXES.md` - 修复状态追踪

---

**最后更新**: 2024-11-10  
**修复作者**: Claude Opus 5.5  
**验证状态**: 代码修复完成，等待实验验证
