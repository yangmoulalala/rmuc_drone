#!/bin/sh
set -eu
BASE=/oem/drone
SUP=/run/drone-policy-supervisor.pid
PIDFILE=/run/drone-policy.pid
LOCK=/run/drone-policy.lock
mkdir "$LOCK" 2>/dev/null || exit 1
child=
stop_child() {
    if [ -n "$child" ]; then
        kill -TERM "$child" 2>/dev/null || true
        i=0
        while kill -0 "$child" 2>/dev/null && [ "$i" -lt 30 ]; do
            sleep 0.1
            i=$((i+1))
        done
        kill -KILL "$child" 2>/dev/null || true
        wait "$child" 2>/dev/null || true
        child=
    fi
    rm -f "$PIDFILE"
}
cleanup() {
    trap - EXIT HUP INT TERM
    stop_child
    rm -f "$SUP"
    rmdir "$LOCK" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM
echo $$ > "$SUP"
while :; do
    # Reload camera_mode, runtime_params (target_color, low_battery, ...) and mtf_calib
    # on every launch/restart so config edits never stay stuck on boot-time arguments.
    . "$BASE/camera_config.sh"
    if [ ! -e "$CAMERA_DEVICE" ] || [ ! -e /dev/ttyS4 ] || [ -d /run/drone-preview.lock ]; then
        sleep 2
        continue
    fi
    rm -f /tmp/drone-policy.status
    if ! "$BASE/prepare_camera.sh"; then sleep 2; continue; fi

    # Prefer MicroSD card (/mnt/sdcard/drone-logs) with 32 MiB files + non-overwriting
    # per-boot archiving; fall back cleanly to 384 KiB /userdata NAND if SD is absent.
    FLIGHT_LOG=/userdata/drone-flight.jsonl
    FLIGHT_LOG_BYTES=393216
    if [ -x "$BASE/mount_sdcard.sh" ]; then
        "$BASE/mount_sdcard.sh" >/dev/null 2>&1 || true
    fi
    if grep -q " /mnt/sdcard " /proc/mounts 2>/dev/null && mkdir -p /mnt/sdcard/drone-logs 2>/dev/null; then
        SD_DIR=/mnt/sdcard/drone-logs
        SD_LOG="$SD_DIR/drone-flight.jsonl"
        if [ -s "$SD_LOG" ]; then
            seq_n=1
            while [ -e "$(printf '%s/flight-%04d.jsonl' "$SD_DIR" "$seq_n")" ]; do
                seq_n=$((seq_n + 1))
            done
            mv "$SD_LOG" "$(printf '%s/flight-%04d.jsonl' "$SD_DIR" "$seq_n")" 2>/dev/null || true
            if [ -s "${SD_LOG}.1" ]; then
                mv "${SD_LOG}.1" "$(printf '%s/flight-%04d.prev.jsonl' "$SD_DIR" "$seq_n")" 2>/dev/null || true
            fi
        fi
        FLIGHT_LOG="$SD_LOG"
        FLIGHT_LOG_BYTES=33554432
    fi

    echo "$(date) starting guarded policy (log=$FLIGHT_LOG cap=$FLIGHT_LOG_BYTES)"
    "$BASE/drone_shadow" "$@" --uart /dev/ttyS4 --log-every 120 \
        --flight-log "$FLIGHT_LOG" --flight-log-bytes "$FLIGHT_LOG_BYTES" \
        --viewer-shm /tmp/drone-viewer.shm --viewer-every 4 \
        --log /tmp/drone-policy.log --status /tmp/drone-policy.status --output policy \
        --target-width 0.135 --target-height 0.125 >/tmp/drone-policy.stderr 2>&1 &
    child=$!
    echo "$child" > "$PIDFILE"
    last_heartbeat=0
    stale=0
    while kill -0 "$child" 2>/dev/null; do
        sleep 2
        frame=0
        ticks=
        if [ -r /tmp/drone-policy.status ]; then
            while IFS='=' read -r key value; do
                case "$key" in frame) frame=$value;; control_ticks) ticks=$value;; esac
            done < /tmp/drone-policy.status
        fi
        # Control remains alive during camera-fault landing. Old runtimes
        # without control_ticks retain the frame heartbeat for rollback.
        heartbeat=${ticks:-$frame}
        if [ "$heartbeat" != 0 ] && [ "$heartbeat" != "$last_heartbeat" ]; then
            stale=0
            last_heartbeat=$heartbeat
        else
            stale=$((stale+2))
        fi
        if [ "$stale" -gt 8 ]; then
            echo "$(date) status heartbeat expired"
            break
        fi
    done
    stop_child
    echo "$(date) runtime stopped; restarting in two seconds"
    sleep 2
done
