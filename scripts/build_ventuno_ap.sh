#!/bin/bash
# Build a VENTUNO Q application-core sample (Zephyr at EL1 under Gunyah, started from GRUB).
#   scripts/build_ventuno_ap.sh <sample-dir> [board] [build-dir] [extra cmake args...]
# board: ventuno_q/qcs8275 (default, the real board) or ventuno_q/qcs8275/qemu.
# Needs ZEPHYR_BASE and ZEPHYR_SDK_INSTALL_DIR (an SDK with aarch64-zephyr-elf), cmake, ninja.
# Output: <build-dir>/zephyr/zephyr.efi (EFI loader + image), zephyr.elf, zephyr.bin.
# Alternate load base: add -DEXTRA_DTC_OVERLAY_FILE=<repo>/platform/ventuno_ap/boards/arduino/ventuno_q/overlays/base_c0000000.overlay
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SAMPLE="${1:?sample dir}"; BOARD="${2:-ventuno_q/qcs8275}"
BDIR="${3:-build/$(basename "$SAMPLE")-$(echo "$BOARD" | tr / _)}"
shift $(( $# < 3 ? $# : 3 ))
: "${ZEPHYR_TOOLCHAIN_VARIANT:=zephyr}"; export ZEPHYR_TOOLCHAIN_VARIANT
cmake -GNinja -S "$SAMPLE" -B "$BDIR" -DBOARD="$BOARD" -DZEPHYR_MODULES="$REPO/platform/ventuno_ap" "$@"
ninja -C "$BDIR"
