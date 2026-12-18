#!/bin/bash
# Build a sample for the K3 application cores (S-mode Zephyr under OpenSBI).
#   scripts/build_k3_ap.sh <sample-dir> [board] [build-dir] [extra cmake args...]
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SAMPLE="${1:?sample dir}"; BOARD="${2:-k3_ap}"
BDIR="${3:-build/$(basename "$SAMPLE")-$(echo "$BOARD" | tr / _)}"
shift $(( $# < 3 ? $# : 3 ))
cmake -GNinja -S "$SAMPLE" -B "$BDIR" -DBOARD="$BOARD" \
  -DZEPHYR_MODULES="$REPO/platform/k3_ap" "$@"
ninja -C "$BDIR"
python3 "$REPO/platform/k3_ap/tools/check_image.py" "$BDIR/zephyr/zephyr.elf" "$BDIR/zephyr/zephyr.bin"
