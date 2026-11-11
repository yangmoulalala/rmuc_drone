#!/usr/bin/env bash
# 3-seed DAgger reproducibility run:  BC(seed s) -> DAgger 15 rounds (seed s).
#   bash tools/dagger_seeds.sh            # seeds 0 1 2, in parallel
#   ROUNDS=15 SEEDS="0 1 2" CFG=cfg/tuned.json bash tools/dagger_seeds.sh
# Results: runs/dg42_s<seed>/{best,last,dataset}.pt, logs runs/dg42_s<seed>.log
# Then:    python tools/eval_seeds.py runs/dg42_s0 runs/dg42_s1 runs/dg42_s2
cd /home/yang/drone || exit 1
PY=.venv/bin/python
CFG=${CFG:-cfg/tuned.json}
ROUNDS=${ROUNDS:-15}
SEEDS=${SEEDS:-"0 1 2"}
find . -name __pycache__ -not -path "./.venv/*" -exec rm -rf {} + 2>/dev/null

run_one() {
  s=$1
  {
    echo "### seed $s  cfg=$CFG  rounds=$ROUNDS  $(date)"
    $PY train/bc.py --cfg "$CFG" --envs 1024 --iters 3000 --seed "$s" --out "runs/bc42_s$s" &&
    $PY train/dagger.py --cfg "$CFG" --init "runs/bc42_s$s/last.pt" --rounds "$ROUNDS" \
        --iters 1500 --envs 512 --seed "$s" --out "runs/dg42_s$s"
    echo "### seed $s finished rc=$?  $(date)"
  } > "runs/dg42_s$s.log" 2>&1
}

for s in $SEEDS; do run_one "$s" & done
wait
echo "all seeds done"
