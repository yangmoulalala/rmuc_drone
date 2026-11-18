#!/usr/bin/env bash
# Compile the pinned stable Betaflight release; never flashes hardware.
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "$0")/../.." && pwd)
SOURCE=${DRONE_FC_SOURCE:-"$ROOT/work/betaflight-2026.6.2"}
SOURCE=$(realpath -m -- "$SOURCE")
OUTPUT="$ROOT/onboard/build/betaflight-2026.6.2"
TOOLS="$ROOT/.toolchains/betaflight"
REV=e0b7bb01b17b21351057e9ead2d1ab39dd44fa16
CONFIG_REV=3a406c5c30c20d7c3bc7dd5ed547cca961baf0a9
mkdir -p "$ROOT/work" "$OUTPUT" "$TOOLS" "$ROOT/work/betaflight-migration/downloads"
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
apply_once "$SOURCE/src/config" "$ROOT/firmware/betaflight/board-2026.6.2.patch"
SDK="$TOOLS/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi"
if [[ ! -f "$SDK/.installed" ]]; then
    make -C "$SOURCE" arm_sdk_install TOOLS_DIR="$TOOLS" DL_DIR="$ROOT/work/betaflight-migration/downloads"
fi
[[ $("$SDK/bin/arm-none-eabi-gcc" -dumpversion) == 13.3.1 ]]
# STM32G474 uses the bundled HAL; avoid hydrating SDKs for unrelated MCUs.
make -C "$SOURCE" hex CONFIG=BETAFPVG473 TOOLS_DIR="$TOOLS" \
    OBJECT_DIR="$OUTPUT/obj" BIN_DIR="$OUTPUT" \
    MAKE_PARALLEL="-j${JOBS:-4}"
ELF="$OUTPUT/obj/betaflight_STM32G474_BETAFPVG473.elf"
"$SDK/bin/arm-none-eabi-objcopy" -O binary --gap-fill 0xff "$ELF" "$OUTPUT/betaflight_2026.6.2_STM32G474_BETAFPVG473.bin"
DRONE_FC_SOURCE="$SOURCE" python3 "$ROOT/tools/test_betaflight_source.py"
DRONE_FC_SOURCE="$SOURCE" python3 "$ROOT/tools/test_fc_snapshot.py"
sha256sum "$OUTPUT"/*.hex "$OUTPUT"/*.bin
