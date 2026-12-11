#!/usr/bin/env python3
"""Check a k3_ap zephyr.bin: RISC-V Image header fields, link address, entry.

usage: check_image.py zephyr.elf zephyr.bin [--ram-base 0x102000000]
Prints the header and exits non-zero if U-Boot booti would reject it or would
place it somewhere other than its link address (ram_base + text_offset).
"""
import struct, subprocess, sys, os

def syms(elf):
    nm = os.environ.get("NM", "riscv64-zephyr-elf-nm")
    out = subprocess.run([nm, elf], capture_output=True, text=True, check=True).stdout
    d = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3:
            d[p[2]] = int(p[0], 16)
    return d

def main():
    elf, binp = sys.argv[1], sys.argv[2]
    ram_base = None
    if "--ram-base" in sys.argv:
        ram_base = int(sys.argv[sys.argv.index("--ram-base") + 1], 0)
    b = open(binp, "rb").read()
    code0, code1, text_off, size, flags, ver, _r1, _r2 = struct.unpack_from("<IIQQQIIQ", b, 0)
    magic = b[48:56]; magic2 = struct.unpack_from("<I", b, 56)[0]
    s = syms(elf)
    hdr = s["__k3ap_image_header"]; start = s["__start"]; end = s["__kernel_ram_end"]
    ok = True
    print(f"image {binp}: {len(b)} bytes, header @ {hdr:#x}, __start @ {start:#x}")
    print(f"  code0 {code0:#010x} code1 {code1:#010x} text_offset {text_off:#x} "
          f"image_size {size:#x} flags {flags} version {ver:#x} magic {magic!r} magic2 {magic2:#x}")
    if magic2 != 0x05435352:
        print("  FAIL magic2 != 'RSC\\x05' (booti: Bad Linux RISCV Image magic)"); ok = False
    if size == 0 or size != end - hdr:
        print(f"  FAIL image_size {size:#x} != __kernel_ram_end - header {end - hdr:#x}"); ok = False
    if hdr % 0x1000:
        print("  FAIL header not page aligned"); ok = False
    base = hdr - text_off
    print(f"  implied U-Boot ram_base = link - text_offset = {base:#x}")
    if ram_base is not None and base != ram_base:
        print(f"  FAIL expected ram_base {ram_base:#x}"); ok = False
    print("  OK" if ok else "  BAD")
    sys.exit(0 if ok else 1)

main()
