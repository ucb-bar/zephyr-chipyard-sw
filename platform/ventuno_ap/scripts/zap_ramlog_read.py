#!/usr/bin/env python3
"""Read the VENTUNO Q Zephyr boot-stage RAM log (format: include/zap_ramlog.h). Read-only.

  sudo python3 zap_ramlog_read.py                 # board: try 0xa04000000 and 0xc4000000 via /proc/kcore
  sudo python3 zap_ramlog_read.py --addr 0xa04000000 --all
  python3 zap_ramlog_read.py --file dump.bin --addr 0x54000000   # QEMU pmemsave dump (file = region)

Sources: /proc/kcore (default; System RAM is readable there, /dev/mem refuses it under
STRICT_DEVMEM), /dev/mem (--devmem, for a region outside System RAM), or a file. Nothing is
written. --pageflags reports how many of the region's pages Linux has allocated since boot
(/proc/kpageflags; pages in use may have overwritten records; the checksums catch that).
"""
import argparse
import mmap
import os
import struct
import sys

MAGIC = 0x31474F4C5250415A
REC_MAGIC = 0x4345525A
HDR = struct.Struct("<QIIIIIIQQ16x")      # magic version rec_size capacity boot next pad cntfrq base
REC = struct.Struct("<IIIHBBQQ")          # magic boot seq stage cpu sum cnt arg
DEFAULT_ADDRS = [0xA04000000, 0xC4000000]
SIZE = 0x200000

STAGES = {
    0x01: "LOADER_ENTRY (GRUB reached the loader)", 0x02: "LOADER_REGION_OK (memory check passed)",
    0x03: "LOADER_GOP", 0x04: "LOADER_EBS_OK", 0x05: "LOADER_JUMP",
    0x82: "LOADER_REGION_FAIL", 0x84: "LOADER_EBS_FAIL", 0x86: "LOADER_ABORT (q)",
    0x87: "LOADER_RESET (ResetSystem)",
    0x10: "Z_EARLY_C (z_prep_c, MMU off)", 0x11: "Z_GIC_UP", 0x12: "Z_CONSOLE",
    0x13: "Z_KERNEL_UP", 0x14: "Z_CPU_ONLINE", 0x15: "Z_MAIN",
    0x20: "TEST", 0x21: "RESULT",
    0xB0: "Z_FATAL", 0xB1: "Z_FATAL_PC", 0xB2: "Z_WATCHDOG",
    0x40: "RESET_REQ", 0xC0: "RESET_FAIL",
}
APPS = {1: "hello_all", 2: "smp_test", 3: "neon_smoke", 4: "xs_periodic"}


def test_name(tid):
    hi, lo = tid >> 8, tid & 0xFF
    if tid == 0x0100:
        return "hello cpus-seen mask"
    if tid == 0x0200:
        return "smp failures"
    if 0x0210 <= tid < 0x0220:
        return f"smp cpu{tid - 0x0210} sem round trip ns"
    if 0x0220 <= tid < 0x0230:
        return f"smp cpu{tid - 0x0220} msleep(10) overshoot us"
    if hi == 0x03:
        return f"neon cpu{lo} (bad<<40|part<<28|MOPS)"
    if 0x0400 <= tid < 0x0410:
        return f"xs cpu{tid - 0x0400} lateness max ns"
    if 0x0410 <= tid < 0x0420:
        return f"xs cpu{tid - 0x0410} lateness p99 ns"
    if 0x0420 <= tid < 0x0430:
        return f"xs cpu{tid - 0x0420} lateness mean ns"
    return f"test 0x{tid:04x}"


def fmt_arg(stage, arg):
    if stage == 0x20:
        tid, val = arg >> 48, arg & 0xFFFFFFFFFFFF
        if (tid >> 8) == 0x03:
            return f"{test_name(tid)}: bad={val >> 40} part=0x{(val >> 28) & 0xfff:03x} {val & 0xfffffff} MOPS"
        return f"{test_name(tid)}: {val}" + (f" (0x{val:x})" if tid == 0x0100 else "")
    if stage == 0x21:
        return f"{APPS.get(arg >> 32, arg >> 32)}: {'PASS' if arg & 1 else 'FAIL'}"
    if stage == 0x01:
        return f"EL{arg >> 32} MPIDR 0x{arg & 0xffffffff:x}"
    if stage == 0x15:
        return APPS.get(arg, str(arg))
    if stage == 0x40:
        return {1: "warm (PSCI SYSTEM_RESET2)", 2: "cold (PSCI SYSTEM_RESET)"}.get(arg, str(arg))
    if stage == 0xB0:
        return f"reason {arg >> 32} ESR 0x{arg & 0xffffffff:08x}"
    if stage in (0x82, 0x84, 0xC0):
        return f"status 0x{arg:x}"
    if stage == 0x13:
        return f"{arg} Hz"
    return f"0x{arg:x}"


def read_kcore(addr, size):
    with open("/proc/kcore", "rb") as f:
        eh = f.read(64)
        if eh[:4] != b"\x7fELF":
            raise OSError("not an ELF kcore")
        phoff, = struct.unpack_from("<Q", eh, 32)
        phentsize, phnum = struct.unpack_from("<HH", eh, 54)
        f.seek(phoff)
        ph = f.read(phentsize * phnum)
        for i in range(phnum):
            p_type, _, p_off, p_vaddr, p_paddr, p_filesz, p_memsz, _ = struct.unpack_from(
                "<IIQQQQQQ", ph, i * phentsize)
            if p_type == 1 and p_paddr != 0xFFFFFFFFFFFFFFFF and p_paddr <= addr and addr + size <= p_paddr + p_filesz:
                f.seek(p_off + (addr - p_paddr))
                return f.read(size)
    raise OSError(f"0x{addr:x} is not in a /proc/kcore RAM segment")


def read_devmem(addr, size):
    fd = os.open("/dev/mem", os.O_RDONLY | os.O_SYNC)
    try:
        m = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ, offset=addr)
        data = bytes(m[:size])
        m.close()
        return data
    finally:
        os.close(fd)


def pageflags(addr, size):
    """approximate count of pages Linux uses: any kpageflags bit set other than BUDDY (tail pages
    of free blocks read 0; some kernel allocations also read 0, so this is a lower bound)"""
    buddy = 1 << 10
    used = 0
    n = size // 4096
    with open("/proc/kpageflags", "rb") as f:
        f.seek((addr // 4096) * 8)
        raw = f.read(n * 8)
    for i in range(n):
        fl, = struct.unpack_from("<Q", raw, i * 8)
        if fl and not fl & buddy:
            used += 1
    return used, n


def parse(data, addr, show_all):
    magic, ver, rsz, cap, boot, nxt, _, cntfrq, base = HDR.unpack_from(data, 0)
    if magic != MAGIC:
        print(f"0x{addr:x}: no RAM log header (magic 0x{magic:016x})")
        return False
    print(f"0x{addr:x}: RAM log v{ver}, header base 0x{base:x}, capacity {cap}, last run {boot}, "
          f"next seq {nxt}, CNTFRQ {cntfrq} Hz")
    recs, bad = [], 0
    for i in range(min(cap, (len(data) - 64) // 32)):
        raw = data[64 + 32 * i: 96 + 32 * i]
        m, b, seq, stage, cpu, s, cnt, arg = REC.unpack(raw)
        if m != REC_MAGIC:
            continue
        if sum(raw) & 0xFF:
            bad += 1
            continue
        recs.append((b, seq, stage, cpu, cnt, arg))
    if bad:
        print(f"  {bad} records with a bad checksum ignored (overwritten?)")
    recs.sort(key=lambda r: (r[0], r[1]))
    runs = sorted({r[0] for r in recs})
    if not runs:
        print("  no valid records")
        return True
    show = runs if show_all else [runs[-1]]
    f = cntfrq or 19200000
    for run in show:
        rr = [r for r in recs if r[0] == run]
        t0 = rr[0][4]
        print(f"--- run {run}: {len(rr)} records" + ("" if run == boot else f" (header says last run {boot})"))
        for b, seq, stage, cpu, cnt, arg in rr:
            c = "L" if cpu == 0xFF else str(cpu)
            print(f"  {seq:6d} +{(cnt - t0) / f:10.6f}s cpu{c:>2} {STAGES.get(stage, f'0x{stage:02x}'):40s} {fmt_arg(stage, arg)}")
        last = rr[-1][2]
        print(f"  last stage: {STAGES.get(last, hex(last))}")
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--addr", type=lambda x: int(x, 0), action="append")
    ap.add_argument("--size", type=lambda x: int(x, 0), default=SIZE)
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--devmem", action="store_true")
    src.add_argument("--file")
    ap.add_argument("--all", action="store_true", help="print every run in the ring, not just the last")
    ap.add_argument("--pageflags", action="store_true")
    a = ap.parse_args()
    addrs = a.addr or ([0] if a.file else DEFAULT_ADDRS)
    for addr in addrs:
        try:
            if a.file:
                with open(a.file, "rb") as f:
                    data = f.read(a.size)
            elif a.devmem:
                data = read_devmem(addr, a.size)
            else:
                data = read_kcore(addr, a.size)
        except OSError as e:
            print(f"0x{addr:x}: cannot read ({e})")
            continue
        if a.pageflags and not a.file:
            try:
                used, n = pageflags(addr, a.size)
                print(f"0x{addr:x}: at least {used}/{n} pages of the region in use by Linux")
            except OSError as e:
                print(f"0x{addr:x}: kpageflags unavailable ({e})")
        parse(data, addr, a.all)


if __name__ == "__main__":
    sys.exit(main())
