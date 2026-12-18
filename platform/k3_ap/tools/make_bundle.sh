#!/bin/bash
# Build the on-site image bundle for the K3 application cores (DEPLOY.md).
#   make_bundle.sh <out-dir> [ModelBlaster dir]
# Every image auto-reboots (SBI SRST cold reboot -> default Linux boot) 60 s
# after its test ends (CONFIG_K3AP_EXIT_REBOOT_DELAY_S=60).
set -euo pipefail
OUT=${1:?out dir}; MB=${2:-/scratch2/dima/k3_kernopt8/modelblaster}
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
CROSS=${CROSS:-/scratch2/dima/misc_sw/XPU-RT/merlin/build_tools/riscv-tools-spacemit/spacemit-toolchain-linux-glibc-x86_64-v1.1.2/bin/riscv64-unknown-linux-gnu-}
mkdir -p "$OUT/build"
R="-DCONFIG_K3AP_EXIT_REBOOT_DELAY_S=60"
b() { # name sample extra...
  local n=$1 s=$2; shift 2
  "$REPO/scripts/build_k3_ap.sh" "$REPO/samples/k3_ap/$s" k3_ap "$OUT/build/$n" $R "$@" > "$OUT/build/$n.log" 2>&1
  python3 "$REPO/platform/k3_ap/tools/check_image.py" "$OUT/build/$n/zephyr/zephyr.elf" \
    "$OUT/build/$n/zephyr/zephyr.bin" --ram-base 0x102000000 >> "$OUT/build/$n.log"
  cp "$OUT/build/$n/zephyr/zephyr.bin" "$OUT/k3ap_$n.bin"
  cp "$OUT/build/$n/zephyr/zephyr.elf" "$OUT/k3ap_$n.elf"
}
b hello hello_harts
b hello_sbicon hello_harts -DCONFIG_UART_CONSOLE=n -DCONFIG_SERIAL=n -DCONFIG_K3AP_SBI_CONSOLE=y
b hello_1cpu hello_harts -DCONFIG_SMP=n -DCONFIG_SCHED_CPU_MASK=n -DCONFIG_MP_MAX_NUM_CPUS=1 -DCONFIG_UART_CONSOLE=n -DCONFIG_SERIAL=n -DCONFIG_K3AP_SBI_CONSOLE=y
b smp smp_test
b vec vec_ime -DMB_DIR="$MB"
b xs_sbi xs_periodic
b xs_sstc xs_periodic -DCONFIG_K3AP_TIMER_SSTC=y
b xs_all_sstc xs_periodic -DCONFIG_K3AP_TIMER_SSTC=y -DEXTRA_CFLAGS=-DXS_CPU_MASK=0xffff
# Linux-side pre-flight: same GEMM cases under Linux on an A100 hart
"${CROSS}gcc" -O2 -static -march=rv64gcv_zba_zbb_zbs -mabi=lp64d \
  -DMB_GEMM_FILE="\"$MB/kernels/ime_k3_a100/ime_k3_a100_matmul_s8_ime_vmadot_8x16x8.c\"" \
  -o "$OUT/vec_ime_linux" "$REPO/samples/k3_ap/vec_ime/host/linux_check.c" -lm
{
  echo "k3_ap deploy bundle, built $(date -Is) on $(hostname)"
  echo "zephyr-chipyard-sw $(git -C "$REPO" rev-parse --short HEAD) ($(git -C "$REPO" rev-parse --abbrev-ref HEAD))$(git -C "$REPO" diff --quiet || echo ' +dirty')"
  echo "zephyr $(git -C "$ZEPHYR_BASE" rev-parse --short HEAD) ($ZEPHYR_BASE)"
  echo "ModelBlaster $(git -C "$MB" rev-parse --short HEAD) ($MB)"
  echo "link 0x102200000 (booti: ram_base 0x102000000 + text_offset 0x200000); load at 0x140000000"
  echo
  echo "file                        bytes   md5                               sha256"
  for f in "$OUT"/k3ap_*.bin "$OUT/vec_ime_linux"; do
    printf "%-26s %7d  %s  %s\n" "$(basename "$f")" "$(stat -c %s "$f")" \
      "$(md5sum "$f" | cut -d' ' -f1)" "$(sha256sum "$f" | cut -d' ' -f1)"
  done
} > "$OUT/MANIFEST.txt"
cat "$OUT/MANIFEST.txt"
