#!/bin/sh
echo "=== Supervisor ==="
if [ -r /run/drone-policy-supervisor.pid ]; then
    pid=$(cat /run/drone-policy-supervisor.pid)
    if kill -0 "$pid" 2>/dev/null; then echo "running pid=$pid"; else echo "stopped (stale pidfile)"; fi
else
    echo "stopped (preview may own camera)"
fi
echo "=== Latest runtime status ==="
cat /tmp/drone-policy.status 2>/dev/null || true
echo "=== Recent supervisor events ==="
tail -6 /tmp/drone-supervisor.log 2>/dev/null || true
