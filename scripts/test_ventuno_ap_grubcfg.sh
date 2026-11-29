#!/bin/bash
# QEMU check of the exact deploy layout: an ext4 "root" filesystem with the board's UUID holding
# /boot/grub/custom.cfg (platform/ventuno_ap/custom.cfg) and /boot/zap/*.efi, read by Ubuntu's
# signed GRUB 2.12-1ubuntu7.3 through a stand-in grub.cfg that, like the board's, sources
# custom.cfg after the Linux entry. The test boots entry "zap>zap-<id>" via default= (the board
# keeps default=0); the images must be QEMU builds renamed to the board names.
#   scripts/test_ventuno_ap_grubcfg.sh <dir with hello_all.efi ...> <outdir> <entry-id> [seconds]
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMG=$(readlink -f "${1:?efi dir}"); OUT=${2:?outdir}; ID=${3:?entry id}; SECS=${4:-30}
mkdir -p "$OUT"; OUT=$(readlink -f "$OUT")
ROOT=$OUT/rootfs; rm -rf "$ROOT"; mkdir -p "$ROOT/boot/grub" "$ROOT/boot/zap"
cp "$REPO/platform/ventuno_ap/custom.cfg" "$ROOT/boot/grub/custom.cfg"
cp "$IMG"/*.efi "$ROOT/boot/zap/"
cat > "$ROOT/boot/grub/grub.cfg" <<CFG
set timeout_style=menu
set timeout=3
set default="zap>$ID"
menuentry 'Ubuntu (stand-in)' --id gnulinux-simple { echo stand-in; sleep 60; }
### as /etc/grub.d/41_custom
if [ -f  \${config_directory}/custom.cfg ]; then
  source \${config_directory}/custom.cfg
elif [ -z "\${config_directory}" -a -f  \$prefix/custom.cfg ]; then
  source \$prefix/custom.cfg
fi
CFG
rm -f "$OUT/root.img"; truncate -s 128M "$OUT/root.img"
mke2fs -q -t ext4 -U e5defb48-4df4-40fc-8f97-7d635b46fcb8 -d "$ROOT" "$OUT/root.img"
# ESP: GRUB plus the board's stub config (search the root UUID, configfile /boot/grub/grub.cfg)
cat > "$OUT/esp_grub.cfg" <<'CFG'
search.fs_uuid e5defb48-4df4-40fc-8f97-7d635b46fcb8 root
set prefix=($root)'/boot/grub'
configfile $prefix/grub.cfg
CFG
ESP=$OUT/esp.img; rm -f "$ESP"; truncate -s 64M "$ESP"; mformat -i "$ESP" -F ::
mmd -i "$ESP" ::/EFI ::/EFI/BOOT
mcopy -i "$ESP" "$ZAP_GRUB" ::/EFI/BOOT/BOOTAA64.EFI
mcopy -i "$ESP" "$OUT/esp_grub.cfg" ::/EFI/BOOT/grub.cfg
MON=$OUT/mon.sock; rm -f "$MON"
"$ZAP_QEMU" -M virt,gic-version=3 -cpu cortex-a76 -smp 8 -m 2G -bios "$ZAP_EDK2" \
  -drive if=virtio,format=raw,file="$ESP" -drive if=virtio,format=raw,file="$OUT/root.img" \
  -device ramfb -display none -serial file:"$OUT/serial.log" -monitor unix:"$MON",server,nowait -no-reboot &
QPID=$!
sleep "$SECS"
echo "screendump $OUT/screen.ppm" | socat - UNIX-CONNECT:"$MON" > /dev/null || true
sleep 1; kill "$QPID" 2>/dev/null || true; wait "$QPID" 2>/dev/null || true
python3 -c "import sys; from PIL import Image; Image.open(sys.argv[1]).save(sys.argv[2])" "$OUT/screen.ppm" "$OUT/screen.png" || true
rm -f "$OUT/screen.ppm"
echo "serial: $OUT/serial.log  screen: $OUT/screen.png"
