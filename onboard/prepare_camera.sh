#!/bin/sh
set -eu
. /oem/drone/camera_config.sh
if pidof drone_shadow >/dev/null 2>&1; then
    echo "Camera is in use by another drone process; stop its preview/service first." >&2
    exit 1
fi
if pidof rkipc >/dev/null 2>&1; then
    killall rkipc
    i=0
    while pidof rkipc >/dev/null 2>&1; do
        i=$((i + 1))
        [ "$i" -lt 150 ] || { echo "rkipc did not stop" >&2; exit 1; }
        sleep 0.1
    done
fi
/oem/drone/camera_reset "$CAMERA_DEVICE"
if [ "$CAMERA_MODE" = raw10 ]; then
    media-ctl -d /dev/media0 -V '"m00_b_sc3336 4-0030":0[fmt:SBGGR10_1X10/1152x320]'
    v4l2-ctl -d /dev/v4l-subdev2 --set-ctrl=exposure=70,vertical_blanking=40,analogue_gain=284,test_pattern=0
else
    media-ctl -d /dev/media0 -V '"m00_b_sc3336 4-0030":0[fmt:SBGGR10_1X10/2304x1296]'
    v4l2-ctl -d /dev/v4l-subdev2 --set-ctrl=exposure=408,vertical_blanking=336,analogue_gain=543,test_pattern=0
fi
