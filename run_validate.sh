#!/bin/bash
# 验证修复效果的完整训练脚本

cd ~/drone
source .venv/bin/activate

echo "=========================================="
echo "  修复验证训练 (150 iters)"
echo "=========================================="
echo ""

# 运行 150 iters 训练
python train/bptt.py \
  --envs 256 \
  --iters 150 \
  --hidden 96 \
  --out runs/validate_fix \
  --ir-p 0.5 \
  --segmented \
  --seed 42 \
  --eval-every 30 \
  2>&1 | tee runs/validate_fix.log

echo ""
echo "=========================================="
echo "  训练完成 - 结果分析"
echo "=========================================="

# 提取关键指标
echo ""
echo "最终评估结果:"
tail -20 runs/validate_fix.log | grep "EVAL"

echo ""
echo "训练日志已保存到: runs/validate_fix.log"
echo "模型已保存到: runs/validate_fix/best.pt"
