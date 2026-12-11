#!/bin/bash
# QEMU rehearsal of a blind one-shot on the VENTUNO Q, RAM log included:
#   ext4 "root" (board UUID) with /boot/grub/grub.cfg carrying the board's 00_header next_entry
#   logic + the stock 41_custom hook, /boot/grub/custom.cfg (platform/ventuno_ap/custom.cfg),
#   /boot/zap/*.efi and a grubenv with next_entry=<entry> (what `grub-reboot` writes)
#   -> boot 1: GRUB consumes next_entry, chainloads the loader -> Zephyr -> warm reset
#   -> boot 2: GRUB default entry 0 ("Ubuntu" stand-in, idles)
#   -> QEMU pmemsave of the log region -> zap_ramlog_read.py --file
# QEMU keeps guest RAM across a system reset, as the board's DRAM should across a warm reset.
#   scripts/test_ventuno_ap_oneshot.sh <dir with QEMU <sample>.efi> <outdir> <entry, e.g. zap>zap-hello> [seconds]
# Env: ZAP_QEMU, ZAP_EDK2, ZAP_GRUB (as test_ventuno_ap_qemu.sh).
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMG=$(readlink -f "${1:?efi dir}"); OUT=${2:?outdir}; ENTRY=${3:?entry}; SECS=${4:-90}
LOG_ADDR=${ZAP_LOG_ADDR:-0x54000000}; LOG_SIZE=${ZAP_LOG_SIZE:-0x200000}
mkdir -p "$OUT"; OUT=$(readlink -f "$OUT")
ROOT=$OUT/rootfs; rm -rf "$ROOT"; mkdir -p "$ROOT/boot/grub" "$ROOT/boot/zap"
cp "$REPO/platform/ventuno_ap/custom.cfg" "$ROOT/boot/grub/custom.cfg"
cp "$IMG"/*.efi "$ROOT/boot/zap/"
# the parts of the board's generated grub.cfg that matter here (00_header, 41_custom)
cat > "$ROOT/boot/grub/grub.cfg" <<'CFG'
if [ -s $prefix/grubenv ]; then
  set have_grubenv=true
  load_env
fi
if [ "${next_entry}" ] ; then
   set default="${next_entry}"
   set next_entry=
   save_env next_entry
   set boot_once=true
else
   set default="0"
fi
set timeout_style=menu
set timeout=3
menuentry 'Ubuntu (stand-in)' --id gnulinux-simple {
	echo 'ZAP-TEST: Linux stand-in booted (boot after the one-shot)'
	sleep 600
}
if [ -f  ${config_directory}/custom.cfg ]; then
  source ${config_directory}/custom.cfg
elif [ -z "${config_directory}" -a -f  $prefix/custom.cfg ]; then
  source $prefix/custom.cfg
fi
CFG
grub-editenv "$ROOT/boot/grub/grubenv" create
grub-editenv "$ROOT/boot/grub/grubenv" set "next_entry=$ENTRY"
rm -f "$OUT/root.img"; truncate -s 128M "$OUT/root.img"
mke2fs -q -t ext4 -U e5defb48-4df4-40fc-8f97-7d635b46fcb8 -d "$ROOT" "$OUT/root.img"
cat > "$OUT/esp_grub.cfg" <<'CFG'
search.fs_uuid e5defb48-4df4-40fc-8f97-7d635b46fcb8 root
set prefix=($root)'/boot/grub'
configfile $prefix/grub.cfg
CFG
ESP=$OUT/esp.img; rm -f "$ESP"; truncate -s 64M "$ESP"; mformat -i "$ESP" -F ::
mmd -i "$ESP" ::/EFI ::/EFI/BOOT
mcopy -i "$ESP" "$ZAP_GRUB" ::/EFI/BOOT/BOOTAA64.EFI
mcopy -i "$ESP" "$OUT/esp_grub.cfg" ::/EFI/BOOT/grub.cfg
MON=$OUT/mon.sock; rm -f "$MON" "$OUT/ramlog.bin"
"$ZAP_QEMU" -M virt,gic-version=3 -cpu cortex-a76 -smp 8 -m 2G -bios "$ZAP_EDK2" \
  -drive if=virtio,format=raw,file="$ESP" -drive if=virtio,format=raw,file="$OUT/root.img" \
  -device ramfb -display none -serial file:"$OUT/serial.log" -monitor unix:"$MON",server,nowait &
QPID=$!
sleep "$SECS"
echo "pmemsave $LOG_ADDR $LOG_SIZE \"$OUT/ramlog.bin\"" | socat - UNIX-CONNECT:"$MON" > /dev/null || true
sleep 1; kill "$QPID" 2>/dev/null || true; wait "$QPID" 2>/dev/null || true
echo "== serial milestones"
tr -d '\r' < "$OUT/serial.log" | sed 's/\x1b\[[0-9;]*[a-zA-Z]//g' | grep -a -E 'zap-efi |zap: |\[zap\]|PASS|FAIL|ZAP-TEST|FATAL|watchdog|UEFI firmware' || true
echo "== RAM log (read back from guest RAM after the reset)"
python3 "$REPO/platform/ventuno_ap/scripts/zap_ramlog_read.py" --file "$OUT/ramlog.bin" --addr "$LOG_ADDR" --all
