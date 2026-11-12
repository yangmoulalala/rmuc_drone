#!/bin/sh
# Minimal camera-only CIF RAW10 probe. No IMU/MCU access.
set -eu

killall rkipc 2>/dev/null || true
i=0
while pidof rkipc >/dev/null 2>&1; do
    i=$((i + 1))
    echo "waiting for rkipc to release camera: ${i}/20"
    [ "$i" -lt 20 ] || { echo "rkipc did not stop" >&2; exit 1; }
    sleep 1
done

media-ctl -d /dev/media0 -V '"m00_b_sc3336 4-0030":0[fmt:SBGGR10_1X10/320x240]'
v4l2-ctl -d /dev/v4l-subdev2 --set-ctrl=exposure=70,vertical_blanking=60,test_pattern=0
v4l2-ctl -d /dev/v4l-subdev2 --list-ctrls | grep -E 'exposure|vertical_blanking|link_frequency|pixel_rate'
media-ctl -d /dev/media0 -p | grep -A3 -B1 'm00_b_sc3336'
/userdata/capture_raw10 /dev/video0 320 240 1 /tmp/camera-320x240.raw10
ls -l /tmp/camera-320x240.raw10
