#!/bin/sh
# Enable RV1103 UART3 using the base tree's uart3m1 pinctrl group.
BASE=/sys/kernel/config/device-tree/overlays/uart3
DTBO=/oem/drone/uart3.dtbo

[ -c /dev/ttyS3 ] && exit 0
[ -f "$DTBO" ] || exit 1
[ -d /sys/kernel/config/device-tree ] || mount -t configfs none /sys/kernel/config 2>/dev/null || true
mkdir -p "$BASE" || exit 1
cat "$DTBO" > "$BASE/dtbo" || exit 1
echo 1 > "$BASE/status" || exit 1
[ -c /dev/ttyS3 ]
