#!/bin/bash
# Board-free checks for the K3 RT24 target:
#  1. host unit test of the mailbox register sequences;
#  2. hello_world, rpmsg_loopback and xs_periodic on the Spike model of the RT24
#     image (same link addresses, mhartid 1).
# Needs the build environment of build_k3_rt24.sh, SPIKE=<spike binary> (one whose
# --hartids works; the chipyard-tapeout riscv-isa-sim build does) and, for
# xs_periodic, XS_OS_DIR=<ModelBlaster>/runtime/modelblaster_pool.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${OUT:-$REPO/build/k3_rt24_spike}"; mkdir -p "$OUT"
SPIKE="${SPIKE:?set SPIKE}"
MEM="-m0xc0860000:0x20000,0x100800000:0x600000"
fail=0

cc -Wall -Wextra -o "$OUT/test_mbox_ll" "$REPO/platform/k3_rt24/tests/mbox_ll/test_mbox_ll.c" \
  && "$OUT/test_mbox_ll" | tee "$OUT/mbox_ll.log" | grep -q '^PASS' || { echo "mbox_ll FAIL"; fail=1; }

run() { # sample, expected line, extra cmake args
  local s="$1" want="$2"; shift 2
  local b="$OUT/$(basename "$s")"
  "$REPO/scripts/build_k3_rt24.sh" "$REPO/samples/k3_rt24/$s" k3_rt24/k3_rt24/spike "$b" "$@" \
    > "$b.build.log" 2>&1 || { echo "$s: build FAIL ($b.build.log)"; fail=1; return; }
  timeout "${SPIKE_TIMEOUT:-60}" "$SPIKE" --isa=rv64imafdc_zicsr_zifencei --hartids=1 -p1 $MEM \
    "$b/zephyr/zephyr.elf" > "$b.run.log" 2>&1
  if grep -q "$want" "$b.run.log"; then echo "$s: PASS"; else echo "$s: FAIL ($b.run.log)"; fail=1; fi
}
run hello_world "mhartid=1 "
run rpmsg_loopback "fake_linux: PASS 16/16"
if [ -n "${XS_OS_DIR:-}" ]; then run xs_periodic "xs_periodic done" -DXS_OS_DIR="$XS_OS_DIR"; fi
exit $fail
