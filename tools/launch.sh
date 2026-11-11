#!/usr/bin/env bash
# Detached launcher (tmux): survives the calling `wsl -e bash -c` shell exiting.
# nohup/setsid from inside `wsl -e` does NOT reliably survive -- use this.
#   bash tools/launch.sh NAME SEED "BC_EXTRA" "DAGGER_EXTRA"
#   tmux ls ; tmux attach -t NAME_sSEED
cd /home/yang/drone || exit 1
S="$1_s$2"
tmux new-session -d -s "$S" "bash tools/dg_variant.sh '$1' '$2' '$3' '$4'"
echo "launched tmux session $S"
