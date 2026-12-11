#!/bin/bash
# Wrap a Zephyr image into the VENTUNO Q EFI loader (zephyr.efi).
#   build_efi.sh <cross-prefix> <zephyr.elf> <zephyr.bin> <out.efi> <load-addr> <region-size> <bootinfo-addr> [tag] [log-addr log-size] [fail-reset]
# <cross-prefix> e.g. .../aarch64-zephyr-elf-   The output is a PE32+ EFI application that is also
# an arm64 Image (see zap_efi_head.S). Fails if the loader objects carry absolute relocations.
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
X=$1; ELF=$2; BIN=$3; OUT=$4; LOAD=$5; REGION=$6; BINFO=$7; TAG=${8:-dev}; LOGA=${9:-0}; LOGS=${10:-0}; FRST=${11:-1}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
W="$(dirname "$OUT")/zap_efi_build"
mkdir -p "$W"
ENTRY=$("${X}readelf" -h "$ELF" | awk '/Entry point address/ {print $4}')
# Zephyr's image header (CONFIG_AARCH64_IMAGE_HEADER) puts "b __start" at the load address; both
# are valid entries. Prefer the ELF entry.
cat > "$W/payload.S" <<EOF
	.section .payload, "a"
	.balign 16
	.globl zap_payload_start, zap_payload_end
zap_payload_start:
	.incbin "$(readlink -f "$BIN")"
zap_payload_end:
EOF
CFLAGS="-O2 -ffreestanding -fno-builtin -fpie -fno-plt -fno-stack-protector -fno-zero-initialized-in-bss
 -mgeneral-regs-only -mstrict-align -fno-asynchronous-unwind-tables -fno-unwind-tables -Wall -Werror
 -I$HERE -I$HERE/../include -DZAP_LOAD_ADDR=${LOAD}ULL -DZAP_REGION_SIZE=${REGION}ULL
 -DZAP_BOOTINFO_ADDR=${BINFO}ULL -DZAP_ENTRY=${ENTRY}ULL -DZAP_BUILD_TAG=\"$TAG\"
 -DZAP_LOG_ADDR=${LOGA}ULL -DZAP_LOG_SIZE=${LOGS}ULL -DZAP_FAIL_RESET=${FRST}"
"${X}gcc" $CFLAGS -c "$HERE/zap_efi.c" -o "$W/zap_efi.o"
"${X}gcc" $CFLAGS -c "$HERE/zap_efi_head.S" -o "$W/zap_efi_head.o"
"${X}gcc" -c "$W/payload.S" -o "$W/payload.o"
# position independence check: only the PE header may hold absolute values
if "${X}objdump" -r "$W/zap_efi.o" | grep -E 'R_AARCH64_(ABS64|ABS32|ADR_GOT|LD64_GOT)' ; then
  echo "build_efi.sh: absolute or GOT relocations in zap_efi.o (not position independent)" >&2; exit 1
fi
"${X}ld" -nostdlib -static -T "$HERE/zap_efi.ld" -Map "$W/zap_efi.map" \
  "$W/zap_efi_head.o" "$W/zap_efi.o" "$W/payload.o" -o "$W/zap_efi.elf"
"${X}objcopy" -O binary "$W/zap_efi.elf" "$OUT"
SZ=$(stat -c %s "$OUT"); IMG=$(( $("${X}nm" "$W/zap_efi.elf" | awk '$3=="_image_size"{print "0x"$1}') ))
if [ "$SZ" -ne "$IMG" ]; then
  # objcopy drops trailing zero pages of .data: pad the file to SizeOfImage (file image == memory)
  truncate -s "$IMG" "$OUT"
fi
echo "zephyr.efi: $OUT ($(stat -c %s "$OUT") B, entry $ENTRY, load $LOAD, region $REGION, bootinfo $BINFO, log $LOGA+$LOGS, fail-reset $FRST)"
