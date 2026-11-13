#!/bin/bash
# Build the reviewed, experimental VGA70 source; never install on a board.
set -euo pipefail
root=$(CDPATH= cd -- "$(dirname -- "$0")/../../../.." && pwd)
sdk=${DRONE_LUCKFOX_SDK:-"$root/.toolchains/luckfox-sdk-resolution"}
kernel="$sdk/sysdrv/source/kernel"
build="$root/onboard/build/kernel-sc3336-vga70"
cc=${DRONE_ARM_PREFIX:-"$root/.toolchains/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-"}
export PATH="$root/.venv/bin:$PATH"
command -v python >/dev/null || { echo 'python executable required (Python 3 is supported)' >&2; exit 2; }
[[ -x "${cc}gcc" && -f "$kernel/Makefile" ]] || { echo 'SDK kernel/toolchain missing; see README.md' >&2; exit 2; }
grep -q 'sc3336_640x480_vga70_override_regs' "$kernel/drivers/media/i2c/sc3336.c" || {
    echo 'Apply the 320x240 patch, then the experimental VGA70 patch first; see README.md' >&2
    exit 2
}
mkdir -p "$build" "$root/onboard/build/arm"
{
    make -C "$kernel" O="$build" ARCH=arm CROSS_COMPILE="$cc" luckfox_rv1106_linux_defconfig
    make -C "$kernel" O="$build" ARCH=arm CROSS_COMPILE="$cc" -j4 modules_prepare
    # No matching vmlinux.symvers is available. Keep the warning visible;
    # this is an offline build, not a completed symbol/ABI or loading test.
    make -C "$kernel" O="$build" ARCH=arm CROSS_COMPILE="$cc" -j4 drivers/media/i2c/sc3336.ko
} 2>&1 | tee "$build/build.log"
install -m 644 "$build/drivers/media/i2c/sc3336.ko" "$root/onboard/build/arm/sc3336-vga70-UNTESTED.ko"
"${cc}readelf" -p .modinfo "$root/onboard/build/arm/sc3336-vga70-UNTESTED.ko"
sha256sum "$root/onboard/build/arm/sc3336-vga70-UNTESTED.ko"
echo 'Built experimental candidate only. No board files, driver binding or services were changed.'
