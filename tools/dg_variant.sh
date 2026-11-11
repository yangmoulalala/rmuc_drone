#!/usr/bin/env bash
# One BC -> DAgger pipeline with arbitrary extra args.
#   bash tools/dg_variant.sh NAME SEED "BC_EXTRA" "DAGGER_EXTRA"
# e.g.
#   bash tools/dg_variant.sh h256 0 "--hidden 256" "--hidden 256 --rounds 15"
# Output: runs/bc_NAME_sSEED, runs/dg_NAME_sSEED, log runs/dg_NAME_sSEED.log
cd /home/yang/drone || exit 1
PY=.venv/bin/python
NAME=$1; SEED=$2; BCX=$3; DGX=$4
CFG=${CFG:-cfg/tuned.json}
OUT=runs/dg_${NAME}_s${SEED}
BC=runs/bc_${NAME}_s${SEED}
{
  echo "### $NAME seed $SEED cfg=$CFG bc[$BCX] dagger[$DGX] $(date)"
  if [ ! -f "$OUT/dataset.pt" ]; then
    $PY train/bc.py --cfg "$CFG" --envs 1024 --iters 3000 --seed "$SEED" --out "$BC" $BCX &&
    $PY train/dagger.py --cfg "$CFG" --init "$BC/last.pt" --seed "$SEED" --out "$OUT" $DGX
  else
    # resume after an interruption (reboot): keeps the aggregated dataset
    $PY train/dagger.py --cfg "$CFG" --resume "$OUT" --seed "$SEED" --out "$OUT" $DGX
  fi
  echo "### $NAME seed $SEED finished rc=$? $(date)"
} >> "$OUT.log" 2>&1
