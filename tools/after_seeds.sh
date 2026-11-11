#!/usr/bin/env bash
# Wait for the 41-dim 3-seed DAgger to finish, evaluate it with the 41-dim
# code snapshot, then launch the 42-dim (k_hat) 3-seed DAgger.
cd /home/yang/drone || exit 1
while pgrep -f "dagger_seeds.sh" >/dev/null || pgrep -f "train/dagger.py" >/dev/null; do sleep 30; done
echo "41-dim seeds finished $(date)"
( cd /tmp/drone41 && /home/yang/drone/.venv/bin/python tools/eval_seeds.py runs/dg_s0 runs/dg_s1 runs/dg_s2 --cfg cfg/tuned.json ) > runs/eval_seeds41.txt 2>&1
echo "41-dim eval written $(date)"
SEEDS="0 1 2" ROUNDS=15 bash tools/dagger_seeds42.sh
echo "42-dim seeds finished $(date)"
.venv/bin/python tools/eval_seeds.py runs/dg42_s0 runs/dg42_s1 runs/dg42_s2 --cfg cfg/tuned.json > runs/eval_seeds42.txt 2>&1
echo "42-dim eval written $(date)"
