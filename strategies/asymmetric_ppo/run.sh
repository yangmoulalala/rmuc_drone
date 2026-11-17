#!/bin/bash
# New experiments go under work/, never overwrite the retained best/.
set -eu
cd "$(dirname "$0")/../.."
out=${1:-work/asymmetric-ppo}
mkdir -p "$out"
for seed in 61 62; do
    .venv/bin/python -m strategies.asymmetric_ppo.train \
        --cfg cfg/hardware-current.json \
        --init strategies/visual_inertial/best/policy.pt \
        --out "$out/seed${seed}" --seed "$seed" --iterations 160 \
        > "$out/train-s${seed}.log" 2>&1
done
