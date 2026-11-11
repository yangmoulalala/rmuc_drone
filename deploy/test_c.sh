#!/usr/bin/env bash
# Verify the C port of the policy against PyTorch, on the host.
#   bash deploy/test_c.sh [ckpt]
# 1. export fp32 C header + golden vectors
# 2. compile deploy/policy.c with the header
# 3. diff every golden output
# 4. repeat for the int8 (per-channel weights) variant
set -euo pipefail
cd "$(dirname "$0")/.."
CKPT="${1:-runs/rec192_s1_r7.pt}"
PY=.venv/bin/python

echo "== ckpt: $CKPT =="

for mode in fp32 int8; do
  FLAG=""
  [ "$mode" = int8 ] && FLAG="--int8"
  $PY -m deploy.export_c --ckpt "$CKPT" --out "deploy/policy_$mode.h" \
      --golden "deploy/golden_$mode.npz" $FLAG >/dev/null
  cp "deploy/policy_$mode.h" deploy/policy.h
  gcc -O2 -o "/tmp/poltest_$mode" deploy/policy.c deploy/policy_test.c -lm -Ideploy
  echo -n "$mode: "
  "/tmp/poltest_$mode" "deploy/golden_$mode.txt"
done
