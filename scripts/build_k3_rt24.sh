#!/bin/bash
# Build a K3 RT24 sample.
#   scripts/build_k3_rt24.sh <sample-dir> [board] [build-dir] [extra cmake args...]
# board: k3_rt24 (default, the real core) or k3_rt24/k3_rt24/spike (Spike model).
# Needs ZEPHYR_BASE, ZEPHYR_SDK_INSTALL_DIR, cmake and ninja (scripts/set_envvars_sdk.sh);
# plain CMake, so no west workspace is required.
# Modules: open-amp + libmetal are needed for the rpmsg samples; point
# K3_RT24_MODULES at a directory holding lib/open-amp and hal/libmetal if they are
# not in a west workspace.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SAMPLE="${1:?sample dir}"; BOARD="${2:-k3_rt24}"
BDIR="${3:-build/$(basename "$SAMPLE")-$(echo "$BOARD" | tr / _)}"
shift $(( $# < 3 ? $# : 3 ))
MODS="$REPO/platform/k3_rt24"
if [ -n "${K3_RT24_MODULES:-}" ]; then
  MODS="$MODS;$K3_RT24_MODULES/lib/open-amp;$K3_RT24_MODULES/hal/libmetal"
fi
# Inside a west workspace the manifest supplies the other modules; outside one
# Zephyr only reads modules from ZEPHYR_MODULES.
if (cd "$ZEPHYR_BASE" && west topdir >/dev/null 2>&1); then MODVAR=ZEPHYR_EXTRA_MODULES; else MODVAR=ZEPHYR_MODULES; fi
cmake -GNinja -S "$SAMPLE" -B "$BDIR" -DBOARD="$BOARD" -D$MODVAR="$MODS" "$@"
ninja -C "$BDIR"
