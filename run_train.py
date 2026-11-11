#!/usr/bin/env python3
"""
训练启动器 - 自动处理环境问题并运行训练

用法:
    python run_train.py quick          # 快速测试 (20 iters)
    python run_train.py full           # 完整训练 (300 iters)
    python run_train.py seed3          # 3种子验证
"""
import sys
import os
import subprocess

# 强制使用虚拟环境的包
venv_packages = os.path.join(os.path.dirname(__file__), '.venv/lib/python3.12/site-packages')
if os.path.exists(venv_packages):
    sys.path.insert(0, venv_packages)

def check_environment():
    """检查并报告环境状态"""
    print("=" * 60)
    print("  环境检查")
    print("=" * 60)

    try:
        import torch
        print(f"✓ PyTorch: {torch.__version__}")
        print(f"  CUDA可用: {torch.cuda.is_available()}")
        if torch.cuda.is_available():
            print(f"  CUDA设备: {torch.cuda.get_device_name(0)}")
    except ImportError as e:
        print(f"✗ PyTorch 未安装: {e}")
        print("\n请安装:")
        print("  pip install torch torchvision")
        sys.exit(1)

    try:
        from sim.params import Params
        p = Params()
        print(f"✓ 参数加载成功")
        print(f"  sigma_v: {p.task.sigma_v}")
    except Exception as e:
        print(f"✗ 参数加载失败: {e}")
        sys.exit(1)

    print("=" * 60)
    print()

def run_training(mode='quick', seed=42):
    """运行训练"""

    if mode == 'quick':
        print("快速测试模式 (20 iters)...")
        cmd = [
            sys.executable, 'train/bptt.py',
            '--envs', '32',
            '--iters', '20',
            '--hidden', '32',
            '--out', 'runs/quicktest',
            '--ir-p', '0.5',
            '--segmented',
            '--seed', str(seed)
        ]

    elif mode == 'full':
        print(f"完整训练模式 (300 iters, seed={seed})...")
        cmd = [
            sys.executable, 'train/bptt.py',
            '--envs', '256',
            '--iters', '300',
            '--hidden', '96',
            '--out', f'runs/full_{seed}',
            '--ir-p', '0.5',
            '--segmented',
            '--seed', str(seed)
        ]

    elif mode == 'seed3':
        print("3种子验证模式 (150 iters × 3)...")
        for s in [0, 1, 2]:
            print(f"\n=== 种子 {s} ===")
            subcmd = [
                sys.executable, 'train/bptt.py',
                '--envs', '256',
                '--iters', '150',
                '--hidden', '96',
                '--out', f'runs/seed{s}',
                '--ir-p', '0.5',
                '--segmented',
                '--seed', str(s)
            ]
            subprocess.run(subcmd, check=True)

        print("\n分析种子方差...")
        subprocess.run([sys.executable, 'tools/seedspread.py'], check=True)
        return

    else:
        print(f"未知模式: {mode}")
        print("用法: python run_train.py [quick|full|seed3] [seed]")
        sys.exit(1)

    subprocess.run(cmd, check=True)

if __name__ == '__main__':
    check_environment()

    mode = sys.argv[1] if len(sys.argv) > 1 else 'quick'
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 42

    try:
        run_training(mode, seed)
        print("\n" + "=" * 60)
        print("  训练完成")
        print("=" * 60)
    except KeyboardInterrupt:
        print("\n训练已中断")
        sys.exit(1)
    except Exception as e:
        print(f"\n✗ 训练失败: {e}")
        sys.exit(1)
