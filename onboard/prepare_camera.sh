#!/bin/sh
set -eu
if pidof drone_shadow >/dev/null 2>&1; then
    echo "Camera is in use by another drone process; stop its preview/service first." >&2
    exit 1
fi
if pidof rkipc >/dev/null 2>&1; then
    killall rkipc
    i=0
    while pidof rkipc >/dev/null 2>&1; do
        i=$((i + 1))
        [ "$i" -lt 50 ] || { echo "rkipc did not stop" >&2; exit 1; }
        sleep 0.1
    done
fi
/oem/drone/camera_reset
