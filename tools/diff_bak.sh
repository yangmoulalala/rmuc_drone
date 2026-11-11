#!/usr/bin/env bash
cd /home/yang/drone || exit 1
for f in sim/params.py sim/env.py sim/camera.py sim/quad.py train/bptt.py; do
  b="$f.bak_review"
  [ -e "$b" ] || continue
  echo "================ $f  (backup -> current) ================"
  diff -u --strip-trailing-cr "$b" "$f" | sed -n '1,120p'
done
