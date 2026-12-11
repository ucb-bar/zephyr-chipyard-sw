#!/usr/bin/env python3
"""Does DRAM keep its contents across a reboot of the VENTUNO Q, and does Linux leave the pages
alone long enough to read them? Checks the assumption the RAM log relies on, from Linux alone.

  sudo python3 zap_dram_retention.py write [--mib 256] [--state F]   # fill + pin pages, stay alive
  (then reboot the board the way the test will: `sudo systemctl reboot`, i.e. PSCI SYSTEM_RESET)
  sudo python3 zap_dram_retention.py check [--state F]                # after the reboot

`write` fills N MiB of its own anonymous memory, one tagged 4 KiB page at a time (magic, run
token, page frame number), mlocks it, records the physical frame of every page from
/proc/self/pagemap in the state file, and then sleeps so the pages stay put until the reboot.
`check` reads those frames back through /proc/kcore and reports how many still carry the tag,
overall and per GiB of physical address. Touches nothing but its own memory and the state file.
"""
import argparse
import ctypes
import json
import mmap
import os
import secrets
import struct
import sys
import time

MAGIC = b"ZAPDRAM1"
PAGE = 4096


def kcore_segments(f):
    eh = f.read(64)
    phoff, = struct.unpack_from("<Q", eh, 32)
    phentsize, phnum = struct.unpack_from("<HH", eh, 54)
    f.seek(phoff)
    ph = f.read(phentsize * phnum)
    segs = []
    for i in range(phnum):
        p_type, _, p_off, _, p_paddr, p_filesz, _, _ = struct.unpack_from("<IIQQQQQQ", ph, i * phentsize)
        if p_type == 1 and p_paddr != 0xFFFFFFFFFFFFFFFF:
            segs.append((p_paddr, p_filesz, p_off))
    return segs


def write(a):
    n = a.mib * 1024 * 1024 // PAGE
    token = secrets.token_bytes(8)
    buf = mmap.mmap(-1, n * PAGE, flags=mmap.MAP_PRIVATE | mmap.MAP_ANONYMOUS)
    libc = ctypes.CDLL(None, use_errno=True)
    addr = ctypes.addressof(ctypes.c_char.from_buffer(buf))
    for i in range(n):
        buf[i * PAGE:i * PAGE + 8] = b"\0" * 8  # fault the page in
    if libc.mlock(ctypes.c_void_p(addr), ctypes.c_size_t(n * PAGE)) != 0:
        print("mlock failed (errno %d); continuing" % ctypes.get_errno())
    pfns = []
    with open("/proc/self/pagemap", "rb") as pm:
        for i in range(n):
            pm.seek(((addr + i * PAGE) // PAGE) * 8)
            e, = struct.unpack("<Q", pm.read(8))
            pfns.append(e & ((1 << 55) - 1) if e >> 63 else 0)
    for i in range(n):
        hdr = MAGIC + token + struct.pack("<QQ", pfns[i], i)
        page = (hdr * (PAGE // len(hdr) + 1))[:PAGE]
        buf[i * PAGE:(i + 1) * PAGE] = page
    with open(a.state, "w") as f:
        json.dump({"token": token.hex(), "pfns": pfns, "time": time.time()}, f)
    present = sum(1 for p in pfns if p)
    lo = min(p for p in pfns if p) * PAGE
    hi = max(pfns) * PAGE
    print(f"wrote {n} tagged pages ({present} with known frames, 0x{lo:x}..0x{hi:x}); state {a.state}")
    print("keeping them pinned until the reboot (Ctrl-C / kill ends the test early)")
    sys.stdout.flush()
    while True:
        time.sleep(3600)


def check(a):
    st = json.load(open(a.state))
    token = bytes.fromhex(st["token"])
    pfns = [p for p in st["pfns"] if p]
    ok, bins = 0, {}
    with open("/proc/kcore", "rb") as f:
        segs = kcore_segments(f)
        for pfn in pfns:
            pa = pfn * PAGE
            g = pa >> 30
            seg = next((s for s in segs if s[0] <= pa < s[0] + s[1]), None)
            hit = False
            if seg:
                f.seek(seg[2] + pa - seg[0])
                d = f.read(32)
                hit = d[:8] == MAGIC and d[8:16] == token and struct.unpack_from("<Q", d, 16)[0] == pfn
            ok += hit
            t = bins.setdefault(g, [0, 0])
            t[0] += hit
            t[1] += 1
    print(f"{ok}/{len(pfns)} tagged pages survived ({100.0 * ok / max(1, len(pfns)):.1f} %), "
          f"written {time.time() - st['time']:.0f} s ago")
    for g in sorted(bins):
        print(f"  {g:3d} GiB (0x{g << 30:x}): {bins[g][0]}/{bins[g][1]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["write", "check"])
    ap.add_argument("--mib", type=int, default=256)
    ap.add_argument("--state", default="/home/arduino/vq/zap_stage/dram_retention.json")
    a = ap.parse_args()
    (write if a.mode == "write" else check)(a)


if __name__ == "__main__":
    main()
