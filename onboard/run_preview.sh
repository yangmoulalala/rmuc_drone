#!/bin/sh
set -eu
EVERY=${1:-4}
PIDFILE=${2:?session pidfile required}
case "$PIDFILE" in /run/drone-preview-*.pid) ;; *) exit 2;; esac
LOCK=/run/drone-preview.lock
mkdir "$LOCK" 2>/dev/null || { echo "Another preview session owns the camera" >&2; exit 1; }
child=
cleanup() {
    trap - EXIT HUP INT TERM
    if [ -n "$child" ]; then
        kill -TERM "$child" 2>/dev/null || true
        wait "$child" 2>/dev/null || true
    fi
    rm -f "$PIDFILE"
    rmdir "$LOCK" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM
echo $$ > "$PIDFILE"
. /oem/drone/camera_config.sh
/oem/drone/prepare_camera.sh
/oem/drone/drone_shadow "$@" --log-every 120 --output shadow --stream-every "$EVERY" \
    --log /tmp/drone-preview.log --status /tmp/drone-preview.status &
child=$!
wait "$child"
