#!/bin/sh
set -eu
for file in /run/drone-policy-supervisor.pid /run/drone-policy.pid; do
    [ -f "$file" ] || continue
    pid=$(cat "$file")
    kill -TERM "$pid" 2>/dev/null || true
    i=0
    while kill -0 "$pid" 2>/dev/null && [ "$i" -lt 100 ]; do
        sleep 0.1
        i=$((i+1))
    done
    if kill -0 "$pid" 2>/dev/null; then
        state=$(awk '{print $3}' "/proc/$pid/stat" 2>/dev/null || true)
        if [ "$state" != Z ]; then echo "process $pid did not stop" >&2; exit 1; fi
    fi
    rm -f "$file"
done
echo "drone policy stopped"
