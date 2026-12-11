#!/bin/bash
# Off-board regression for the k3_ap target: QEMU (virt, AIA, 16 harts, VLEN 1024,
# OpenSBI) and Spike (1 hart, VLEN 1024, upstream OpenSBI v1.6 fw_jump, IME model).
#   test_models.sh <work-dir>
# Needs (see platform/k3_ap/README.md "Off-board tests"):
#   ZEPHYR_BASE etc. (/scratch/dima/k3_zephyr_ap/env.sh), qemu-system-riscv64 >= 8
#   MB_DIR        ModelBlaster checkout            (default /scratch2/dima/k3_kernopt8/modelblaster)
#   SPIKE         spike binary with --extlib        (default /scratch/dima/spike_timing/install/bin/spike)
#   SPIKE_PREFIX  spike install prefix (headers)    (default dirname of bin/..)
#   FW_JUMP       OpenSBI generic fw_jump.elf, FW_JUMP_ADDR=0x80200000
#   UBOOT_QEMU    u-boot.bin of the K3 U-Boot tree (spacemit-com/uboot-2022.10 289dc2b),
#                 qemu-riscv64_smode_defconfig + AUTOBOOT_KEYED "s", BOOTDELAY 0, CMD_MD5SUM
# Prints one line per test and a summary; logs in <work-dir>/*.log.
set -u
W=${1:?work dir}; mkdir -p "$W"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
T="$REPO/platform/k3_ap/tools"
MB_DIR=${MB_DIR:-/scratch2/dima/k3_kernopt8/modelblaster}
SPIKE=${SPIKE:-/scratch/dima/spike_timing/install/bin/spike}
SPIKE_PREFIX=${SPIKE_PREFIX:-$(dirname "$(dirname "$SPIKE")")}
FW_JUMP=${FW_JUMP:-/scratch/dima/k3_zephyr_ap/builds/opensbi-generic/platform/generic/firmware/fw_jump.elf}
UBOOT_QEMU=${UBOOT_QEMU:-/scratch/dima/k3_zephyr_ap/builds/uboot-qemu/u-boot.bin}
pass=0; fail=0
res() { if grep -a -q -E "$2" "$3"; then echo "PASS $1"; pass=$((pass+1)); else echo "FAIL $1 ($3)"; fail=$((fail+1)); fi; }
build() { "$REPO/scripts/build_k3_ap.sh" "$REPO/samples/k3_ap/$1" "$2" "$W/$3" "${@:4}" > "$W/$3.build.log" 2>&1 \
  || { echo "FAIL build $3 ($W/$3.build.log)"; fail=$((fail+1)); return 1; }; }

# --- QEMU: raw Image straight from OpenSBI (random boot hart -> hand-off path)
for s in hello_harts smp_test; do
  build $s k3_ap/k3_ap/qemu q-$s && { "$T/run_qemu.sh" "$W/q-$s/zephyr/zephyr.bin" 90 > "$W/q-$s.log" 2>&1
  res "qemu $s (16 harts, AIA)" "$s PASS" "$W/q-$s.log"; }
done
build vec_ime k3_ap/k3_ap/qemu q-vec_ime -DMB_DIR="$MB_DIR" && { "$T/run_qemu.sh" "$W/q-vec_ime/zephyr/zephyr.bin" 60 > "$W/q-vec_ime.log" 2>&1
  res "qemu vec_ime (RVV VLEN 1024; IME steps skip)" "vec_ime PASS" "$W/q-vec_ime.log"; }
for m in sbi sstc; do
  X=(); [ $m = sstc ] && X=(-DCONFIG_K3AP_TIMER_SSTC=y)
  build xs_periodic k3_ap/k3_ap/qemu q-xs-$m "${X[@]}" && { "$T/run_qemu.sh" "$W/q-xs-$m/zephyr/zephyr.bin" 90 > "$W/q-xs-$m.log" 2>&1
  res "qemu xs_periodic timer=$m (functional; QEMU timing is not meaningful)" "xs_periodic done" "$W/q-xs-$m.log"; }
done
# real-board link address (0x1_0220_0000), SBI console, entered as ELF by OpenSBI with 8 GiB RAM
build hello_harts k3_ap q-k3addr -DCONFIG_UART_CONSOLE=n -DCONFIG_SERIAL=n -DCONFIG_K3AP_SBI_CONSOLE=y -DCONFIG_K3AP_EXIT_POWEROFF=y && {
  timeout -k 2 60 qemu-system-riscv64 -machine virt,aia=aplic-imsic -cpu rv64,v=true,vlen=1024,zba=true,zbb=true,zbs=true,sstc=true \
    -smp 16 -m 8G -bios default -nographic -no-reboot -kernel "$W/q-k3addr/zephyr/zephyr.elf" > "$W/q-k3addr.log" 2>&1
  res "qemu hello_harts at the K3 link address 0x102200000" "hello_harts PASS" "$W/q-k3addr.log"; }

# --- K3 U-Boot 2022.10 (same booti code as the board) in QEMU, driven by the on-site script
if [ -f "$UBOOT_QEMU" ]; then
  build hello_harts k3_ap/k3_ap/qemu q-uboot -DCONFIG_K3AP_EXIT_POWEROFF=n -DCONFIG_K3AP_EXIT_REBOOT_DELAY_S=2 && {
    rm -rf "$W/disk_root"; mkdir -p "$W/disk_root/zephyr_k3ap"; cp "$W/q-uboot/zephyr/zephyr.bin" "$W/disk_root/zephyr_k3ap/k3ap_hello_qemu.bin"
    rm -f "$W/bootfs.img"; /sbin/mke2fs -q -t ext4 -d "$W/disk_root" "$W/bootfs.img" 16M
    timeout -k 2 90 qemu-system-riscv64 -machine virt,aia=aplic-imsic -cpu rv64,v=true,vlen=1024,zba=true,zbb=true,zbs=true,sstc=true \
      -smp 16 -m 512 -bios default -display none -monitor none -serial pty -no-reboot -kernel "$UBOOT_QEMU" \
      -drive file="$W/bootfs.img",format=raw,if=none,id=d0 -device virtio-blk-device,drive=d0 > "$W/q-uboot.qemu" 2>&1 &
    qp=$!; pty=""; for i in $(seq 50); do pty=$(grep -o "/dev/pts/[0-9]*" "$W/q-uboot.qemu" | head -1); [ -n "$pty" ] && break; sleep 0.1; done
    rm -f "$W/q-uboot.log"
    python3 "$T/k3ap_console.py" --port "$pty" --image k3ap_hello_qemu.bin \
      --md5 "$(md5sum "$W/q-uboot/zephyr/zephyr.bin" | cut -d' ' -f1)" --iface virtio --part 0 \
      --ram-base 0x80000000 --load-addr 0x84000000 --log "$W/q-uboot.log" --timeout 60 > /dev/null 2>&1
    wait $qp
    res "K3 U-Boot: keyed stop 's', bdinfo, ext4 load, md5sum, booti, PASS, SRST reboot" "verdict: PASS" "$W/q-uboot.log"; }
else
  echo "SKIP U-Boot booti flow (UBOOT_QEMU=$UBOOT_QEMU missing)"
fi

# --- Spike: one hart, OpenSBI fw_jump, raw Image via --kernel
if [ -x "$SPIKE" ] && [ -f "$FW_JUMP" ]; then
  "$T/spike_ime/build.sh" "$SPIKE_PREFIX" "$W" > "$W/spike_ime.build.log" 2>&1
  SP=("$SPIKE" --isa=rv64gcv_zba_zbb_zbs_zicntr_zvl1024b -p1)
  build hello_harts k3_ap/k3_ap/spike s-hello && { timeout 120 "${SP[@]}" --kernel="$W/s-hello/zephyr/zephyr.bin" "$FW_JUMP" > "$W/s-hello.log" 2>&1
    res "spike hello_harts" "hello_harts PASS" "$W/s-hello.log"; }
  build vec_ime k3_ap/k3_ap/spike s-vec -DMB_DIR="$MB_DIR" -DVEC_ASSUME_IME=ON && {
    timeout 900 "${SP[@]}" --extlib="$W/libspike_ime.so" --extension=spacemit_ime --kernel="$W/s-vec/zephyr/zephyr.bin" "$FW_JUMP" > "$W/s-vec.log" 2>&1
    res "spike vec_ime with IME model (ModelBlaster GEMM IME path vs golden)" "vec_ime PASS \(0 failures, 0 skipped\)" "$W/s-vec.log"; }
  build xs_periodic k3_ap/k3_ap/spike s-xs -DEXTRA_CFLAGS="-DN_ITER=300 -DXS_CPU_MASK=1" && { timeout 300 "${SP[@]}" --kernel="$W/s-xs/zephyr/zephyr.bin" "$FW_JUMP" > "$W/s-xs.log" 2>&1
    res "spike xs_periodic (functional)" "xs_periodic done" "$W/s-xs.log"; }
else
  echo "SKIP Spike tests (SPIKE=$SPIKE or FW_JUMP=$FW_JUMP missing)"
fi
echo "summary: $pass passed, $fail failed"
[ $fail = 0 ]
