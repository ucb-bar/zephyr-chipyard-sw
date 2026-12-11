#!/bin/bash
# Build the four VENTUNO Q samples for the QEMU stand-in and boot each through
# edk2 -> GRUB -> chainloader -> EFI loader -> Zephyr (scripts/test_ventuno_ap_qemu.sh).
#   XS_OS_DIR=<dir with C454-fixed xs_os.h> scripts/test_ventuno_ap_all.sh <outdir>
# Pass criteria (serial log): hello_all PASS, smp_test PASS, neon_smoke PASS, xs_periodic
# "sleep_until origin check ok" (no release >= 100 ms late; TCG timing says nothing about the
# board's real lateness). Screenshots of the ramfb "HDMI" in <outdir>/<sample>/screen.png.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT=$(readlink -f "${1:?outdir}"); mkdir -p "$OUT"
: "${XS_OS_DIR:?set XS_OS_DIR}"
B=ventuno_q/qcs8275/qemu
declare -A SECS=([hello_all]=25 [smp_test]=60 [neon_smoke]=60 [xs_periodic]=40)
declare -A PASS=([hello_all]="hello_all: cpus seen mask 0xff (PASS)" [smp_test]="smp_test: PASS"
  [neon_smoke]="neon_smoke: PASS" [xs_periodic]="sleep_until origin check ok")
rc=0
for s in hello_all smp_test neon_smoke xs_periodic; do
  extra=(); [ $s = xs_periodic ] && extra=(-DXS_OS_DIR="$XS_OS_DIR" -DN_ITER=3000)
  if ! "$REPO/scripts/build_ventuno_ap.sh" "$REPO/samples/ventuno_ap/$s" $B "$OUT/build/$s" "${extra[@]}" \
       > "$OUT/build_$s.log" 2>&1; then echo "$s: BUILD FAILED"; rc=1; continue; fi
  "$REPO/scripts/test_ventuno_ap_qemu.sh" "$OUT/build/$s/zephyr/zephyr.efi" "$OUT/$s" "${SECS[$s]}" \
    > /dev/null 2>&1
  if tr -d '\r' < "$OUT/$s/serial.log" | grep -qF "${PASS[$s]}"; then echo "$s: PASS"; else echo "$s: FAIL"; rc=1; fi
done
exit $rc
