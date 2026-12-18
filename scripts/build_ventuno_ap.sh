#!/bin/bash
# Build a VENTUNO Q application-core sample (Zephyr at EL1 under Gunyah, started from GRUB).
#   scripts/build_ventuno_ap.sh <sample-dir> [board] [build-dir] [extra cmake args...]
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SAMPLE="${1:?sample dir}"; BOARD="${2:-ventuno_q/qcs8275}"
BDIR="${3:-build/$(basename "$SAMPLE")-$(echo "$BOARD" | tr / _)}"
shift $(( $# < 3 ? $# : 3 ))
: "${ZEPHYR_TOOLCHAIN_VARIANT:=zephyr}"; export ZEPHYR_TOOLCHAIN_VARIANT
cmake -GNinja -S "$SAMPLE" -B "$BDIR" -DBOARD="$BOARD" -DZEPHYR_MODULES="$REPO/platform/ventuno_ap" "$@"
ninja -C "$BDIR"
