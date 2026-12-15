#!/usr/bin/env bash
# Compile pinned Betaflight 2026.6.2 for V2 LYIF722DUAL (STM32F722); never flashes hardware.
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "$0")/../.." && pwd)
SOURCE=${DRONE_FC_SOURCE:-"$ROOT/work/betaflight-2026.6.2"}
SOURCE=$(realpath -m -- "$SOURCE")
OUTPUT="$ROOT/onboard/build/betaflight-2026.6.2"
TOOLS="$ROOT/.toolchains/betaflight"
REV=e0b7bb01b17b21351057e9ead2d1ab39dd44fa16
CONFIG_REV=3a406c5c30c20d7c3bc7dd5ed547cca961baf0a9
mkdir -p "$ROOT/work" "$OUTPUT" "$TOOLS" "$TOOLS/downloads"
if [[ ! -d "$SOURCE/.git" ]]; then
    git clone --depth 1 --branch 2026.6.2 https://github.com/betaflight/betaflight.git "$SOURCE"
fi
[[ $(git -C "$SOURCE" rev-parse HEAD) == "$REV" ]]
git -C "$SOURCE" submodule update --init -- src/config lib/modules/dronecan/libcanard
[[ $(git -C "$SOURCE/src/config" rev-parse HEAD) == "$CONFIG_REV" ]]
apply_once() {
    local checkout=$1 patch=$2
    if ! git -C "$checkout" apply --reverse --check "$patch" 2>/dev/null; then
        git -C "$checkout" apply --check "$patch"
        git -C "$checkout" apply "$patch"
    fi
}
apply_once "$SOURCE" "$ROOT/firmware/betaflight/companion-2026.6.2.patch"
apply_once "$SOURCE/src/config" "$ROOT/firmware/betaflight/board-lyif722dual-2026.6.2.patch"
SDK="$TOOLS/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi"
if [[ ! -f "$SDK/.installed" ]]; then
    make -C "$SOURCE" arm_sdk_install TOOLS_DIR="$TOOLS" DL_DIR="$TOOLS/downloads"
fi
[[ $("$SDK/bin/arm-none-eabi-gcc" -dumpversion) == 13.3.1 ]]
make -C "$SOURCE" hex CONFIG=LYIF722DUAL TOOLS_DIR="$TOOLS" \
    OBJECT_DIR="$OUTPUT/obj-lyif722dual" BIN_DIR="$OUTPUT" \
    MAKE_PARALLEL="-j${JOBS:-4}"
ELF="$OUTPUT/obj-lyif722dual/betaflight_STM32F722_LYIF722DUAL.elf"
"$SDK/bin/arm-none-eabi-objcopy" -O binary --gap-fill 0xff "$ELF" "$OUTPUT/betaflight_2026.6.2_STM32F722_LYIF722DUAL.bin"
sha256sum "$OUTPUT"/betaflight_2026.6.2_STM32F722_LYIF722DUAL.hex "$OUTPUT"/betaflight_2026.6.2_STM32F722_LYIF722DUAL.bin
