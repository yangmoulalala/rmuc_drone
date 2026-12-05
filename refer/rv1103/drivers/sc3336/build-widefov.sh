#!/bin/bash
# Build the wide-FOV high-FPS SC3336 kernel module offline (never touches a board).
set -euo pipefail
root=$(CDPATH= cd -- "$(dirname -- "$0")/../../../.." && pwd)
sdk=${DRONE_LUCKFOX_SDK:-"$root/.toolchains/luckfox-sdk-resolution"}
kernel="$sdk/sysdrv/source/kernel"
build="$root/onboard/build/kernel-sc3336-widefov"
cc=${DRONE_ARM_PREFIX:-"$root/.toolchains/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-"}
export PATH="$root/.venv/bin:$PATH"
command -v python >/dev/null || { echo 'python executable required (Python 3 is supported)' >&2; exit 2; }
[[ -x "${cc}gcc" && -f "$kernel/Makefile" ]] || { echo 'SDK kernel/toolchain missing; see README.md' >&2; exit 2; }
grep -q 'sc3336_1152x320_92fps_patch' "$kernel/drivers/media/i2c/sc3336.c" || {
    echo 'Apply sc3336-320x240-120fps.patch, then sc3336-widefov-highfps.patch first; see README.md' >&2
    exit 2
}
mkdir -p "$build" "$root/onboard/build/arm"
{
    make -C "$kernel" O="$build" ARCH=arm CROSS_COMPILE="$cc" luckfox_rv1106_linux_defconfig
    make -C "$kernel" O="$build" ARCH=arm CROSS_COMPILE="$cc" -j4 modules_prepare
    make -C "$kernel" O="$build" ARCH=arm CROSS_COMPILE="$cc" -j4 drivers/media/i2c/sc3336.ko
} 2>&1 | tee "$build/build.log"
"${cc}strip" --strip-unneeded "$build/drivers/media/i2c/sc3336.ko" -o "$root/onboard/build/arm/sc3336-widefov.ko"
chmod 644 "$root/onboard/build/arm/sc3336-widefov.ko"
"${cc}readelf" -p .modinfo "$root/onboard/build/arm/sc3336-widefov.ko"
sha256sum "$root/onboard/build/arm/sc3336-widefov.ko"
echo 'Built sc3336-widefov.ko offline. No board files were changed.'
