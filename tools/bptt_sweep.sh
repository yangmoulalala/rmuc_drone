#!/usr/bin/env bash
# BPTT learning-rate sweep from the same DAgger checkpoint.
# BPTT is non-stationary (the update changes which states you visit), so Adam's
# effective step size has to be much smaller than for the stationary BC fits.
set -u
cd /home/yang/drone
LR=${1:-1e-5}
IT=${2:-30}
echo "===== lr=$LR iters=$IT"
.venv/bin/python train/bptt.py --envs 1024 --iters "$IT" --d-max 3 --horizon 150 \
  --lr "$LR" --eval-every 10 --init runs/dagger/last.pt --out "runs/lr$LR" 2>&1 \
  | grep -E 'it=|EVAL|initialised|device'
