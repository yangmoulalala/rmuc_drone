#!/bin/bash
# 训练启动脚本 - 自动处理环境问题

set -e

echo "=========================================="
echo "  无人机穿越训练启动"
echo "=========================================="

# 查找可用的 Python + torch 环境
PYTHON=""

# 方案1: 尝试虚拟环境 Python (优先)
if [ -f ".venv/bin/python3" ]; then
    if .venv/bin/python3 -c "import torch" 2>/dev/null; then
        PYTHON=".venv/bin/python3"
        echo "✓ 使用虚拟环境: .venv/bin/python3"
    fi
fi

# 方案2: 尝试系统 Python
if [ -z "$PYTHON" ]; then
    for py in python3 python python3.12 python3.11; do
        if command -v $py &>/dev/null; then
            if $py -c "import torch" 2>/dev/null; then
                PYTHON=$py
                echo "✓ 使用系统 Python: $py"
                break
            fi
        fi
    done
fi

# 方案3: 通过 PYTHONPATH 使用虚拟环境的包
if [ -z "$PYTHON" ] && [ -d ".venv/lib/python3.12/site-packages" ]; then
    for py in python3 python python3.14; do
        if command -v $py &>/dev/null; then
            export PYTHONPATH=".venv/lib/python3.12/site-packages:$PYTHONPATH"
            if $py -c "import torch" 2>/dev/null; then
                PYTHON=$py
                echo "✓ 使用 Python + venv packages: $py"
                break
            fi
        fi
    done
fi

if [ -z "$PYTHON" ]; then
    echo "❌ 错误: 找不到安装了 PyTorch 的 Python 环境"
    echo ""
    echo "请安装 PyTorch:"
    echo "  pip install torch torchvision"
    echo ""
    echo "或激活已有的虚拟环境:"
    echo "  source .venv/bin/activate"
    exit 1
fi

# 验证依赖
echo ""
echo "验证环境..."
$PYTHON -c "
import torch
from sim.params import Params
print(f'  torch: {torch.__version__}')
print(f'  CUDA可用: {torch.cuda.is_available()}')
p = Params()
print(f'  sigma_v: {p.task.sigma_v}')
print(f'  ✓ 所有依赖正常')
"

# 解析命令行参数
MODE=${1:-quick}
SEED=${2:-42}

echo ""
case $MODE in
    quick)
        echo "快速测试模式 (20 iters)..."
        $PYTHON train/bptt.py --envs 32 --iters 20 --hidden 32 \
            --out runs/quicktest --ir-p 0.5 --segmented --seed $SEED
        ;;

    full)
        echo "完整训练模式 (300 iters)..."
        $PYTHON train/bptt.py --envs 256 --iters 300 --hidden 96 \
            --out runs/full_$SEED --ir-p 0.5 --segmented --seed $SEED
        ;;

    seed3)
        echo "3种子验证模式 (150 iters × 3)..."
        for s in 0 1 2; do
            echo ""
            echo "=== 种子 $s ==="
            $PYTHON train/bptt.py --envs 256 --iters 150 --hidden 96 \
                --out runs/seed$s --ir-p 0.5 --segmented --seed $s
        done
        echo ""
        echo "分析种子方差..."
        $PYTHON tools/seedspread.py
        ;;

    *)
        echo "用法: $0 [quick|full|seed3] [seed]"
        echo ""
        echo "模式:"
        echo "  quick  - 快速测试 (20 iters, 32 envs)"
        echo "  full   - 完整训练 (300 iters, 256 envs)"
        echo "  seed3  - 3种子验证 (150 iters × 3)"
        exit 1
        ;;
esac

echo ""
echo "=========================================="
echo "  训练完成"
echo "=========================================="
