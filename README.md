# 140×140mm 窄框穿越项目

基于视觉-IMU的自主无人机穿越任务，使用可微分仿真 + BPTT 训练策略。

---

## 🎯 任务

从 5-15m 任意方位起飞，自主飞向并穿过 140×140mm 静态门框，穿框速度越快越好。

**约束**:
- 机载算力: SG2002 (1 TOPS NPU)
- 相机: 30 fps，无外部定位
- 速度范围: 1-4 m/s
- 横向余量: ±25mm（默认参数，yaw 0°）

---

## 📋 快速开始

### 1. 硬件可行性检查（必须先做）
```bash
python sim/preflight_check.py
```

### 2. 训练（当前配方：BC → DAgger，宽 192）
```bash
# 后台启动（tmux，机器重启后重跑同一命令即从 dataset.pt 续训）
bash tools/launch.sh rec192 0 "--hidden 192"   "--hidden 192 --rounds 20 --envs 1024 --iters 3000 --max-data 8000000 --near-weight 4 --band-mult 3 1 1 1"
# 日志：runs/dg_rec192_s0.log；7–8 轮即可 >97%（选模种子）
```

### 3. 留出评估（测试种子 98765，分距离段）
```bash
python tools/eval_seeds.py runs/dg_rec192_s0 --which best --n 2048
```

### 4. 可视化报告
```bash
python tools/collect_viz.py --ckpt runs/h192near_r22.pt && python tools/build_report.py
# → runs/report.html
```

> `train/bptt.py`（截断 BPTT）保留用于诊断；从随机初始化或从好策略微调都没能训出可用策略，见 AGENTS.md §7 #14、#17。

---

## 📁 项目结构

```
drone/
├── docs/                       # 设计文档
│   ├── 01_framework.md         # 总体架构
│   ├── 02_policy_design.md     # 策略设计
│   ├── 03_paper_review.md      # 论文复核（诊断报告）
│   └── 04_fixes_applied.md     # 修复记录
├── sim/                        # 仿真环境
│   ├── env.py                  # GapEnv（可微分环境）
│   ├── params.py               # 参数配置
│   ├── quad.py                 # 四旋翼动力学
│   ├── camera.py               # 相机投影 + 感知
│   └── preflight_check.py      # 硬件检查脚本 ⭐
├── train/                      # 训练脚本
│   ├── bptt.py                 # BPTT 训练（主入口）
│   ├── policy.py               # MLP 策略网络
│   ├── dagger.py               # DAgger（专家数据）
│   └── bc.py                   # 行为克隆
├── tools/                      # 诊断工具
│   ├── seedspread.py           # 种子方差分析
│   ├── gradterms.py            # 梯度归因
│   ├── costterms.py            # 代价项分析
│   ├── bias.py                 # 终端误差分析
│   └── ...                     # 其他诊断脚本（20+）
├── M0_CHECKLIST.md             # 硬件测量清单 ⭐
├── CRITICAL_FIXES.md           # 修复追踪表 ⭐
├── FIXES_SUMMARY.md            # 修复总结 ⭐
└── README.md                   # 本文件
```

---

## 🔧 关键修复（2026-11-10）

本项目刚完成系统性修复，解决了 7 个关键问题：

1. ✅ **硬件可行性检查** - `sim/preflight_check.py`
2. ✅ **速度估计噪声** - 模拟真机 σ_v=0.05 m/s
3. ✅ **训练/评估分布匹配** - 强制远距训练
4. ✅ **分段 BPTT** - 梯度条件数优化
5. ✅ **文档矛盾修正** - yaw 约束说明
6. ✅ **M0 检查清单** - 硬件测量流程
7. ✅ **自动化验证** - `test_fixes.sh`

详见 `FIXES_SUMMARY.md` 和 `CRITICAL_FIXES.md`。

---

## 📊 性能指标

### 当前状态（2026-11-11，留出测试种子，3 种子）
- **成功率: 97.3% ± 0.2%**（种子 0/1/2：97.0 / 97.3 / 97.5%）
- 1.5–3 m 近距起点: 92.9% ± 2.4%（唯一低于 95% 的分段）
- 过门速度 1.79 m/s，成功穿越平均余量 +18 mm
- 同条件特权专家: 100%

### 历史（修复前，docs/03，旧仿真参数，不可比）
- 成功率: 23.2%
- 碰撞率: 62.2%
- 超时率: 0.4%
- 种子std: 0.050

### 目标
- 成功率: > 60%（仿真）
- 真机: ≥ 7/10

---

## 🎓 理论基础

### 参考论文
1. **UZH CoRL'26** - 可微分仿真 + BPTT
2. **ZJU SciRob'26** - Sensorimotor policy
3. **MonoRace** - 视觉-IMU 融合

### 核心方法
- **BPTT** (Backprop Through Time) - 全链路可微分训练
- **Informed Reset** - 中途状态采样（ZJU Algorithm S1）
- **分段 BPTT** - 解决长 horizon 梯度爆炸

### 观测设计（42 维，偏航无关；第 41 维为在线推力效率估计 k_hat，见 AGENTS.md §4.4）
```
0-2   g_b      重力方向（机体系）
3-5   ω        角速率
6-7   uv       门中心归一化像素
8     valid    检测有效性
9     log_r    距离代理
10    aspect   表观长宽比
11-13 n_b      门法向（机体系）
14    mode     检测模式（blob/quad）
15-16 uv_prev  前一帧中心
17    dlogr    尺寸变化率
18    age      丢帧计数
19-34 a_hist   动作历史（4帧）
35-37 o_b      门相对位置（机体系）
38-40 o_dot    相对速度（带噪声）⭐
```

---

## 🧪 实验验证

### A. 种子方差测试
```bash
for seed in 0 1 2; do
  python train/bptt.py --envs 256 --iters 150 --ir-p 0.5 \
    --seed $seed --out runs/seed$seed --segmented
done
python tools/seedspread.py
```

### B. 速度噪声影响
```bash
# 理想（无噪声）
python -c "from sim.params import Params; p=Params(); p.task.sigma_v=0.0; p.to_json('cfg/ideal.json')"
python train/bptt.py --envs 256 --iters 150 --cfg cfg/ideal.json --out runs/ideal

# 现实（有噪声）
python train/bptt.py --envs 256 --iters 150 --out runs/real

# 比较
python tools/eval_seeds.py runs/ideal runs/real   # 分段对比
```

### C. 强制远距训练效果
比较 `--ir-p 0.3` vs `--ir-p 0`（force_fresh_batch 已随截断 BPTT 重写删除，见 docs/05）

---

## 🚀 里程碑

### M0: 硬件可行性验证（1-2天）⭐ 当前阶段
- [ ] 完成 `M0_CHECKLIST.md` 的 5 大类测量
- [ ] 运行 `python sim/preflight_check.py --cfg M0.json`
- [ ] 判定: 横向余量 ≥ 10mm

### M1: 仿真验证（1周）
- [x] 3种子训练，成功率 > 30%（达成：97.3% ± 0.2%，2026-11-11）
- [ ] 速度噪声影响 < 30%
- [ ] 种子std < 0.05

### M2: 慢速短距验证（1周）
- [ ] 真机 3m，2 m/s
- [ ] 成功率 ≥ 8/10

### M3: 远距验证（1周）
- [ ] 15m 任意方位
- [ ] 捕获成功率 ≥ 8/10

### M4: 提速（持续）
- [ ] 拐点速度（成功率-速度曲线）
- [ ] 最优工作点 2-3.5 m/s

---

## 📖 阅读顺序

1. **快速上手**: `README.md` (本文件) → `FIXES_SUMMARY.md`
2. **硬件验证**: `M0_CHECKLIST.md` → `python sim/preflight_check.py`
3. **理解设计**: `docs/01_framework.md` → `docs/02_policy_design.md`
4. **诊断问题**: `docs/03_paper_review.md`
5. **修复记录**: `CRITICAL_FIXES.md` → `docs/04_fixes_applied.md`

---

## 🛠️ 依赖

- Python 3.12
- PyTorch 2.6.0+cu124
- NumPy, Matplotlib, SymPy

---

## 📝 许可

参考论文使用 GPL-3.0，本项目代码待定。

---

**最后更新**: 2026-11-10  
**状态**: 见 docs/05_review_fixes.md（2026-11-10 复核后重写训练循环）  
**下一步**: 完成 M0 硬件测量
