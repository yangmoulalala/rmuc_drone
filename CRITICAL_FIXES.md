# 关键修复清单 (2024-11-10)

## 🔴 已识别的阻断性问题

### 1. 硬件可行性未验证 ⚠️ BLOCKER
**状态**: 所有关键参数仍是估算值，未实测
**风险**: 如果 `2 × half_span >= 140mm`，任务物理上不可能完成
**修复**: 
- ✅ 添加 `sim/preflight_check.py` - 启动时强制检查
- ⬜ 完成 M0 里程碑测量（见 `M0_CHECKLIST.md`）

### 2. 训练/评估分布不匹配
**问题**: `ir_p=0.5` 训练时一半从中途开始，但评估从远距开始
**后果**: 策略从未见过完整的 15m→0m 轨迹
**修复**: 
- ✅ `train/bptt.py:174` - 混合训练：每5个batch强制一次 `ir_p=0.0`
- ✅ 评估始终用 `ir_p=0.0`（已正确）

### 3. 分段BPTT未实现
**问题**: `--segmented` flag 存在但训练循环未使用
**后果**: H=150 时梯度范数爆炸到 604-41147
**修复**: 
- ✅ `train/bptt.py:164` - h_train 已接入
- ✅ 添加 informed_p 距离约束（防止片段内无法穿门）

### 4. 速度估计理想化
**问题**: 观测用真实速度 `self.s.v`，真机会有 σ_v≈0.05 m/s 误差
**后果**: 仿真成功率会比真机高 3-5 倍
**修复**:
- ✅ `sim/env.py` - 添加 `v_obs` 噪声，观测里用噪声版本

### 5. 超时惩罚不可达（已在 docs/03 发现）
**问题**: horizon=150 但训练只跑 60 步
**状态**: ✅ 代码已修复（`env.horizon` 动态设置）
**验证**: 需确认修复后超时率从 78% 降到合理值

### 6. 代价函数 Bug
- ✅ `w_act` 恒为 0 的 bug 已修复（`docs/03:186`）
- ✅ margin 软门改硬门已修复（`docs/03:95`）

## ⚠️ 架构问题（中期重构）

### 7. 缺失分层架构
**设计**: `docs/01` 要求 SEARCH→TRACK→ALIGN→TERMINAL
**现状**: 只有端到端 MLP
**建议**: 
- 先做传统基线（PnP + SE(3)）
- 成功率 > 60% 再训学习策略
- 或分阶段训练（终端→接近→端到端）

### 8. SG2002 部署未实现
**缺失**: INT8 量化、ONNX 导出、C 代码生成
**优先级**: 低（先让仿真工作）

## 📋 实验验证缺失

### 9. 种子方差未量化
**要求**: 任何 "+X%" 声明必须跑 ≥3 种子
**标准**: `mean ± std`，< 5 点差异标为不显著
**工具**: `tools/seedspread.py` 已存在

### 10. 消融实验为零
需要：
- 关掉 `w_margin`: 成功率变化？
- 关掉 informed reset: 远距成功率？
- 理想观测（零噪声）: 性能上界？

## 📝 文档问题

### 11. 自相矛盾
- `docs/02:46` 说 "yaw 无约束"
- `docs/03:62` 证明 "yaw -0.23 mm/度"
- **修复**: ✅ 更新 `docs/02_policy_design.md`

### 12. TODO 未追踪
- 17 个 `TODO` 在 `sim/params.py`
- **修复**: ✅ 创建 `M0_CHECKLIST.md`

---

## 修复执行顺序

1. ✅ 添加硬件检查脚本
2. ✅ 修复训练分布混合
3. ✅ 添加速度估计噪声  
4. ✅ 更新文档 `docs/02`
5. ✅ 创建 M0 检查清单
6. ⬜ 运行验证实验（需用户执行）

## 验证测试

```bash
# 1. 硬件检查
python sim/preflight_check.py

# 2. 训练（修复后）
python train/bptt.py --envs 256 --iters 100 --segmented --ir-p 0.5 --seed 0

# 3. 种子方差测试
for seed in 0 1 2; do
  python train/bptt.py --envs 256 --iters 150 --ir-p 0.5 --seed $seed --out runs/seed$seed
done

# 4. 评估
python tools/seedspread.py runs/seed{0,1,2}
```

---

**下一步**: 完成 M0 里程碑实测，填写 `M0_CHECKLIST.md`
