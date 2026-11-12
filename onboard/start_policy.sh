#!/bin/sh
set -eu

SUP=/run/drone-policy-supervisor.pid
if [ -f "$SUP" ] && kill -0 "$(cat "$SUP")" 2>/dev/null; then
    echo "drone policy supervisor already running: $(cat "$SUP")"
    exit 0
fi
if pidof drone_shadow >/dev/null; then
    echo "another capture process owns the camera" >&2
    exit 1
fi
if [ -d /run/drone-preview.lock ]; then echo "preview owns camera" >&2; exit 1; fi
rm -f "$SUP" /run/drone-policy.pid /tmp/drone-policy.status
rmdir /run/drone-policy.lock 2>/dev/null || true
nohup /oem/drone/policy_supervisor.sh >>/tmp/drone-supervisor.log 2>&1 </dev/null &
i=0
while [ "$i" -lt 80 ]; do
    if [ -s /tmp/drone-policy.status ]; then
        echo "guarded policy ready: $(cat /run/drone-policy.pid)"
        exit 0
    fi
    sleep 0.1
    i=$((i+1))
done
echo "supervisor started; runtime still waiting for hardware (see /tmp/drone-supervisor.log)"
