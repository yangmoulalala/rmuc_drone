# 训练指南 - PyTorch 环境问题解决

## 问题诊断

当前环境存在 PyTorch C 扩展加载失败的问题：

```
ImportError: Failed to load PyTorch C extensions
```

**根因**：虚拟环境的 Python 符号链接在 WSL 文件系统中损坏。

---

## 解决方案

### 方案 A：重建虚拟环境（推荐）

```bash
cd //wsl.localhost/ubuntu24/home/yang/drone

# 1. 删除损坏的虚拟环境
rm -rf .venv

# 2. 使用系统 Python 重建
python3 -m venv .venv

# 3. 激活环境
source .venv/bin/activate

# 4. 安装依赖
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu124
pip install numpy matplotlib sympy

# 5. 验证安装
python -c "import torch; print(f'torch {torch.__version__}')"

# 6. 运行训练
python train/bptt.py --envs 32 --iters 20 --out runs/test --ir-p 0.5 --segmented
```

### 方案 B：使用 Conda 环境

```bash
# 1. 创建新环境
conda create -n drone python=3.12 -y
conda activate drone

# 2. 安装 PyTorch
conda install pytorch torchvision torchaudio pytorch-cuda=12.4 -c pytorch -c nvidia

# 3. 安装其他依赖
pip install matplotlib sympy

# 4. 运行训练
python train/bptt.py --envs 32 --iters 20 --out runs/test --ir-p 0.5 --segmented
```

### 方案 C：直接在 WSL Ubuntu 中操作

如果上述方案仍有问题，直接在 WSL 终端中操作：

```bash
# 在 WSL Ubuntu 终端中运行（不通过 Windows 路径）
cd ~/drone

# 检查虚拟环境
ls -la .venv/bin/python*

# 如果符号链接正常，激活并运行
source .venv/bin/activate
python train/bptt.py --envs 32 --iters 20 --out runs/test --ir-p 0.5 --segmented
```

---

## 已应用的修复验证

所有代码修复已完成，现在需要验证：

### 1. 硬件检查（无需 torch）
```bash
# 这个可以用系统 Python 直接运行
python3 sim/preflight_check.py
```

### 2. 参数验证（无需 torch）
```bash
python3 -c "from sim.params import Params; p=Params(); print(f'sigma_v: {p.task.sigma_v}')"
```

### 3. 训练测试（需要 torch）

**快速测试**（20 iters，约 2-5 分钟）：
```bash
python train/bptt.py --envs 32 --iters 20 --hidden 32 \
  --out runs/quicktest --ir-p 0.5 --segmented --seed 42
```

**完整训练**（300 iters，约 30-60 分钟）：
```bash
python train/bptt.py --envs 256 --iters 300 --hidden 96 \
  --out runs/full --ir-p 0.5 --segmented --seed 0
```

**3 种子验证**（推荐，评估修复效果）：
```bash
for seed in 0 1 2; do
  python train/bptt.py --envs 256 --iters 150 --hidden 96 \
    --out runs/seed$seed --ir-p 0.5 --segmented --seed $seed
done

# 分析种子方差
python tools/seedspread.py
```

---

## 预期结果

### 修复前（docs/03）
- 成功率: 23.2%
- 碰撞率: 62.2%
- 超时率: 0.4%
- 种子方差: ±5%

### 修复后目标
- 成功率: > 30%（短期）→ > 60%（长期）
- 碰撞率: < 50%
- 超时率: < 5%
- 种子方差: < 5%

### 关键指标验证

训练日志中应看到：

1. **每 5 个 iter 有远距训练**：
   ```
   it=5 d_max=15.0 succ=0.xxx
   ```

2. **超时率下降**（从 78% → < 5%）

3. **代价项平衡**（不再被 margin 项主导 86%）

---

## 故障排除

### Q: ImportError: No module named 'torch'
**A**: 虚拟环境未激活或 torch 未安装
```bash
source .venv/bin/activate
pip list | grep torch
```

### Q: ImportError: Failed to load PyTorch C extensions
**A**: 虚拟环境损坏，按方案 A 重建

### Q: CUDA out of memory
**A**: 减少并行环境数
```bash
python train/bptt.py --envs 128 ...  # 从 256 降到 128
```

### Q: 训练很慢
**A**: 检查是否使用 GPU
```python
import torch
print(torch.cuda.is_available())  # 应该是 True
```

如果是 False，重装 CUDA 版本的 torch：
```bash
pip uninstall torch
pip install torch --index-url https://download.pytorch.org/whl/cu124
```

---

## 修复清单

- ✅ `sim/preflight_check.py` - 硬件检查脚本
- ✅ `sim/params.py:144` - 添加 sigma_v=0.05
- ✅ `sim/env.py:433-445` - 速度噪声注入
- ✅ `train/bptt.py:48-73` - force_fresh 参数
- ✅ `train/bptt.py:181-183` - 强制远距训练
- ✅ `docs/02_policy_design.md` - yaw 约束说明
- ✅ 配套文档（README, M0_CHECKLIST, FIXES_SUMMARY 等）

---

**下一步**：重建虚拟环境 → 运行快速测试 → 验证修复效果
