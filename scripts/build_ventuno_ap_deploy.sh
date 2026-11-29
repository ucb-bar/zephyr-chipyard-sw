#!/bin/bash
# Build the board images of all four samples for both load bases and stage a deploy bundle:
#   XS_OS_DIR=<C454-fixed xs_os.h dir> scripts/build_ventuno_ap_deploy.sh <bundle-dir>
# Bundle: zap/<sample>.efi (base 0xa_0000_0000), zap/<sample>_c0.efi (base 0xc000_0000),
# custom.cfg (non-default GRUB entries), tools/ (Linux RAM-log reader, DRAM retention check),
# SHA256SUMS. See platform/ventuno_ap/DEPLOY.md.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT=$(readlink -f "${1:?bundle dir}"); mkdir -p "$OUT/zap" "$OUT/build"
: "${XS_OS_DIR:?set XS_OS_DIR}"
OV="$REPO/platform/ventuno_ap/boards/arduino/ventuno_q/overlays/base_c0000000.overlay"
for s in hello_all smp_test neon_smoke xs_periodic; do
  extra=(); [ $s = xs_periodic ] && extra=(-DXS_OS_DIR="$XS_OS_DIR")
  "$REPO/scripts/build_ventuno_ap.sh" "$REPO/samples/ventuno_ap/$s" ventuno_q/qcs8275 "$OUT/build/$s" "${extra[@]}" > "$OUT/build/$s.log" 2>&1
  cp "$OUT/build/$s/zephyr/zephyr.efi" "$OUT/zap/$s.efi"
  "$REPO/scripts/build_ventuno_ap.sh" "$REPO/samples/ventuno_ap/$s" ventuno_q/qcs8275 "$OUT/build/${s}_c0" "${extra[@]}" \
    -DEXTRA_DTC_OVERLAY_FILE="$OV" > "$OUT/build/${s}_c0.log" 2>&1
  cp "$OUT/build/${s}_c0/zephyr/zephyr.efi" "$OUT/zap/${s}_c0.efi"
done
cp "$REPO/platform/ventuno_ap/custom.cfg" "$OUT/custom.cfg"
mkdir -p "$OUT/tools"
cp "$REPO/platform/ventuno_ap/scripts/zap_ramlog_read.py" "$REPO/platform/ventuno_ap/scripts/zap_dram_retention.py" "$OUT/tools/"
(cd "$OUT" && sha256sum custom.cfg zap/*.efi tools/*.py > SHA256SUMS)
cat "$OUT/SHA256SUMS"
