#!/usr/bin/env bash
# Run DAgger from an existing BC checkpoint (or resume if dataset.pt exists).
#   bash tools/dg_from_bc.sh NAME SEED "DAGGER_EXTRA"
# Uses runs/bc_NAME_sSEED/last.pt; writes runs/dg_NAME_sSEED (+ .log).
cd /home/yang/drone || exit 1
PY=.venv/bin/python
NAME=$1; SEED=$2; DGX=$3
CFG=${CFG:-cfg/tuned.json}
OUT=runs/dg_${NAME}_s${SEED}
BC=runs/bc_${NAME}_s${SEED}
{
  echo "### $NAME seed $SEED (from BC) dagger[$DGX] $(date)"
  if [ -f "$OUT/dataset.pt" ]; then
    $PY train/dagger.py --cfg "$CFG" --resume "$OUT" --seed "$SEED" --out "$OUT" $DGX
  else
    $PY train/dagger.py --cfg "$CFG" --init "$BC/last.pt" --seed "$SEED" --out "$OUT" $DGX
  fi
  echo "### $NAME seed $SEED finished rc=$? $(date)"
} >> "$OUT.log" 2>&1
