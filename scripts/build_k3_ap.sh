#!/bin/bash
# Build a sample for the K3 application cores (S-mode Zephyr under OpenSBI).
#   scripts/build_k3_ap.sh <sample-dir> [board] [build-dir] [extra cmake args...]
# board: k3_ap (default, the real K3), k3_ap/k3_ap/qemu, k3_ap/k3_ap/spike.
# ZEPHYR_BASE must be an upstream Zephyr with S-mode external-SBI support
# (validated: zephyrproject-rtos/zephyr main add26c0, 4.5.99, 2026-11-28);
# the chipyard fork (4.2.99) lacks it. Environment: /scratch/dima/k3_zephyr_ap/env.sh.
# Output: <build-dir>/zephyr/zephyr.bin is the bootable Image (RISC-V Image
# header at offset 0) for U-Boot booti, QEMU -kernel and Spike --kernel.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SAMPLE="${1:?sample dir}"; BOARD="${2:-k3_ap}"
BDIR="${3:-build/$(basename "$SAMPLE")-$(echo "$BOARD" | tr / _)}"
shift $(( $# < 3 ? $# : 3 ))
cmake -GNinja -S "$SAMPLE" -B "$BDIR" -DBOARD="$BOARD" \
  -DZEPHYR_MODULES="$REPO/platform/k3_ap" "$@"
ninja -C "$BDIR"
python3 "$REPO/platform/k3_ap/tools/check_image.py" "$BDIR/zephyr/zephyr.elf" "$BDIR/zephyr/zephyr.bin"
