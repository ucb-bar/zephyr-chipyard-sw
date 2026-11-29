#!/bin/bash
# Run a k3_ap/k3_ap/qemu image the way the K3 boots it: OpenSBI (QEMU's
# bundled fw_dynamic, -bios default) enters the raw Image (RISC-V Image
# header at 0x8020_0000) in S-mode with a0 = boot hart, a1 = FDT.
#   run_qemu.sh <zephyr.bin> [seconds=20] [smp=16] [extra qemu args...]
# AIA on (-M virt,aia=aplic-imsic: OpenSBI then uses the IMSIC M-file for
# IPIs, as on the K3), V with VLEN 1024 (A100), Sstc, Zba/Zbb/Zbs.
set -u
BIN=${1:?zephyr.bin}; T=${2:-20}; SMP=${3:-16}; shift $(( $# < 3 ? $# : 3 ))
exec timeout --foreground -k 2 "$T" qemu-system-riscv64 -machine virt,aia=aplic-imsic \
  -cpu rv64,v=true,vlen=1024,zba=true,zbb=true,zbs=true,sstc=true \
  -smp "$SMP" -m 512 -bios default -nographic -no-reboot -kernel "$BIN" "$@"
