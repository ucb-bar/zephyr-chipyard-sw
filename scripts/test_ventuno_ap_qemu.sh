#!/bin/bash
# End-to-end QEMU check of the VENTUNO Q deploy path:
#   edk2 (ArmVirtQemu) -> Ubuntu 24.04's signed grubaa64.efi -> grub.cfg menu entry
#   -> "chainloader zephyr.efi" (or "linux") -> EFI loader -> ExitBootServices -> Zephyr,
# with a ramfb (or virtio-gpu) GOP framebuffer standing in for HDMI.
#
#   scripts/test_ventuno_ap_qemu.sh <zephyr.efi> <outdir> [seconds] [mode]
# mode: chain (default) | linux | gpu (virtio-gpu GOP instead of ramfb) | menu (stop in GRUB menu)
# Env: ZAP_QEMU (qemu-system-aarch64), ZAP_EDK2 (QEMU_EFI.fd), ZAP_GRUB (grubaa64.efi[.signed]),
# ZAP_QEMU_MEM (guest RAM, default 2G; 41G puts RAM under the board base 0xa_0000_0000).
# Output in <outdir>: serial.log (UEFI + GRUB + loader + Zephyr text), screen.png (framebuffer
# screendump at the end), grub.cfg, esp.img.
set -euo pipefail
EFI=$(readlink -f "${1:?zephyr.efi}"); OUT=${2:?outdir}; SECS=${3:-25}; MODE=${4:-chain}
: "${ZAP_QEMU:?set ZAP_QEMU}"; : "${ZAP_EDK2:?set ZAP_EDK2}"; : "${ZAP_GRUB:?set ZAP_GRUB}"
mkdir -p "$OUT"; OUT=$(readlink -f "$OUT")
DEF=1; [ "$MODE" = menu ] && DEF=0
LOADCMD="chainloader /zap/zephyr.efi"; [ "$MODE" = linux ] && LOADCMD="linux /zap/zephyr.efi"
# Same shape as the board's entry in DEPLOY.md, with default=1 so the test boots Zephyr unattended.
cat > "$OUT/grub.cfg" <<EOF
set timeout=2
set timeout_style=menu
set default=$DEF
menuentry 'Ubuntu (stand-in)' {
	echo 'stand-in for the Linux entry'
	sleep 60
}
menuentry 'Zephyr (VENTUNO Q application cores, test)' --id zephyr-test {
	insmod part_gpt
	insmod fat
	insmod chain
	search --no-floppy --file --set=root /zap/zephyr.efi
	echo 'Loading Zephyr ...'
	$LOADCMD
	boot
}
EOF
ESP=$OUT/esp.img
rm -f "$ESP"; truncate -s 64M "$ESP"
mformat -i "$ESP" -F -v ZAPESP ::
mmd -i "$ESP" ::/EFI ::/EFI/BOOT ::/EFI/ubuntu ::/zap
mcopy -i "$ESP" "$ZAP_GRUB" ::/EFI/BOOT/BOOTAA64.EFI
mcopy -i "$ESP" "$OUT/grub.cfg" ::/EFI/BOOT/grub.cfg
mcopy -i "$ESP" "$OUT/grub.cfg" ::/EFI/ubuntu/grub.cfg
mcopy -i "$ESP" "$EFI" ::/zap/zephyr.efi
DISP="-device ramfb"; [ "$MODE" = gpu ] && DISP="-device virtio-gpu-pci"
MON=$OUT/mon.sock; rm -f "$MON"
"$ZAP_QEMU" -M virt,gic-version=3 -cpu cortex-a76 -smp 8 -m "${ZAP_QEMU_MEM:-2G}" -bios "$ZAP_EDK2" \
  -drive if=virtio,format=raw,file="$ESP" $DISP -display none \
  -serial file:"$OUT/serial.log" -monitor unix:"$MON",server,nowait -no-reboot &
QPID=$!
sleep "$SECS"
echo "screendump $OUT/screen.ppm" | socat - UNIX-CONNECT:"$MON" > /dev/null || true
sleep 1
kill "$QPID" 2>/dev/null || true
wait "$QPID" 2>/dev/null || true
python3 - "$OUT/screen.ppm" "$OUT/screen.png" <<'EOF' || true
import sys
from PIL import Image
Image.open(sys.argv[1]).save(sys.argv[2])
EOF
rm -f "$OUT/screen.ppm"
echo "serial: $OUT/serial.log  screen: $OUT/screen.png"
