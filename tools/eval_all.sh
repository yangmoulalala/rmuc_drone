#!/usr/bin/env bash
set -u
cd /home/yang/drone
for c in "$@"; do
  echo "##### $c"
  .venv/bin/python tools/eval.py --ckpt "$c" --bands 2>&1 \
    | grep -E '===|succ |cost:|marg |yaw|roll|tilt|steps'
done
