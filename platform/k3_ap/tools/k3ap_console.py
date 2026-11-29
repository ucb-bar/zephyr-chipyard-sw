#!/usr/bin/env python3
"""On-site driver for booting a k3_ap Zephyr image from the K3's U-Boot prompt.

Never writes the U-Boot environment, flash or any file on the board: it only
types interactive U-Boot commands (setenv-free), so the next power cycle boots
Linux exactly as before. See platform/k3_ap/DEPLOY.md.

usage:
  k3ap_console.py --port /dev/serial/by-id/usb-1a86_...  --image k3ap_hello.bin \
      [--md5 <hex>] [--source disk|ymodem] [--part 0:2] [--dir /zephyr_k3ap] \
      [--log run.log] [--timeout 180] [--stop-only]

Steps (each echoed to the log):
  1. Wait for the board: the operator power-cycles it now. Send 's' every 20 ms
     (CONFIG_AUTOBOOT_KEYED, stop string "s", bootdelay 0) until the "=> "
     prompt appears.
  2. bdinfo: require DRAM bank 0 start = 0x102000000 (the image is linked at
     0x1_0220_0000 = ram_base + text_offset; booti moves it there).
  3. Load the image to 0x140000000 (kernel_addr_r):
       disk:   scsi scan; load scsi <part> 0x140000000 <dir>/<image>
       ymodem: loady 0x140000000, file sent with `sb` (lrzsz) over the port.
     md5sum the loaded bytes and compare with --md5 (from MANIFEST.txt).
  4. booti 0x140000000 - ${fdtcontroladdr}   (or --fdt-file: the Linux DTB at 0x138000000)
  5. Log until "PASS"/"FAIL"/"done" marker plus a quiet period, "k3ap: rebooting",
     or --timeout. Exit code 0 if a PASS marker (or "xs_periodic done") was seen.
With --stop-only: stop at the U-Boot prompt and exit (the operator types).
"""
import argparse
import os
import re
import subprocess
import sys
import time

import serial

LOAD_ADDR = "0x140000000"
RAM_BASE = 0x102000000


class Con:
    def __init__(self, port, baud, log):
        self.s = serial.Serial(port, baud, timeout=0.02)
        self.log = open(log, "a", buffering=1) if log else None
        self.buf = ""
        self.closed = False

    def _rx(self):
        if self.closed:
            return False
        try:
            d = self.s.read(4096)
        except serial.SerialException as e:  # port gone (e.g. QEMU pty after reset)
            self.closed = True
            self.note(f"serial port closed: {e}")
            return False
        if d:
            t = d.decode("utf-8", "replace")
            sys.stdout.write(t)
            sys.stdout.flush()
            if self.log:
                self.log.write(t)
            self.buf += t
            self.buf = self.buf[-200000:]
        return bool(d)

    def note(self, msg):
        line = f"\n[k3ap_console {time.strftime('%H:%M:%S')}] {msg}\n"
        sys.stdout.write(line)
        if self.log:
            self.log.write(line)

    def send(self, text):
        self.s.write(text.encode())

    def expect(self, pattern, timeout, since=None):
        start = len(self.buf) if since is None else since
        t0 = time.time()
        while time.time() - t0 < timeout:
            self._rx()
            m = re.search(pattern, self.buf[start:])
            if m:
                return m
        return None

    def cmd(self, line, timeout=30):
        mark = len(self.buf)
        self.send(line + "\n")
        m = self.expect(r"\n=> ", timeout, since=mark)
        return self.buf[mark:] if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--image", help="image file name (disk) or local path (ymodem)")
    ap.add_argument("--md5", help="expected md5 of the image (MANIFEST.txt)")
    ap.add_argument("--source", choices=["disk", "ymodem"], default="disk")
    ap.add_argument("--iface", default="scsi", help="U-Boot block interface (K3: scsi = UFS)")
    ap.add_argument("--part", default="0:2", help="dev:part of bootfs (K3: sda2 = scsi 0:2)")
    ap.add_argument("--ram-base", type=lambda x: int(x, 0), default=RAM_BASE,
                    help="expected bdinfo DRAM start (QEMU tests: 0x80000000)")
    ap.add_argument("--load-addr", default=LOAD_ADDR)
    ap.add_argument("--fdt-addr", default="0x138000000", help="where --fdt-file goes (fdt_addr_r)")
    ap.add_argument("--fdt-file", default=None,
                    help="load this DTB from the same partition to 0x138000000 (fdt_addr_r) and\n"
                    "pass it to booti instead of ${fdtcontroladdr}, e.g. spacemit/6.18.3-rt/k3-pico-itx.dtb")
    ap.add_argument("--dir", default="/zephyr_k3ap", help="directory on bootfs")
    ap.add_argument("--log", default=None)
    ap.add_argument("--timeout", type=int, default=180)
    ap.add_argument("--wait", type=int, default=300, help="seconds to wait for U-Boot")
    ap.add_argument("--stop-only", action="store_true")
    a = ap.parse_args()

    c = Con(a.port, a.baud, a.log)
    c.note(f"port {a.port}: power-cycle the K3 now; sending 's' until the U-Boot prompt")
    t0 = time.time()
    got = False
    while time.time() - t0 < a.wait:
        c.send("s")
        c._rx()
        if re.search(r"\n=> ?$", c.buf[-400:]) or c.buf.rstrip().endswith("=>"):
            got = True
            break
        time.sleep(0.02)
    if not got:
        c.note("no U-Boot prompt; board probably booted Linux (nothing changed). Abort.")
        return 2
    time.sleep(0.3)
    c.send("\n")
    c.expect(r"\n=> ", 5)
    c.note("at the U-Boot prompt (autoboot stopped; environment untouched)")
    if a.stop_only:
        return 0

    out = c.cmd("bdinfo")
    m = re.search(r"-> start\s*=\s*(0x[0-9a-fA-F]+)", out or "")
    if not m or int(m.group(1), 16) != a.ram_base:
        c.note(f"ABORT: DRAM bank 0 start {m.group(1) if m else '?'} != {a.ram_base:#x}; "
               "the image would run at the wrong address. Type 'boot' to continue to Linux.")
        return 3

    if a.source == "disk":
        c.cmd(f"{a.iface} scan", 60)
        out = c.cmd(f"load {a.iface} {a.part} {a.load_addr} {a.dir}/{os.path.basename(a.image)}", 60)
        if not out or "bytes read" not in out:
            c.note("ABORT: load failed. Type 'boot' to continue to Linux.")
            return 4
    else:
        c.send(f"loady {a.load_addr}\n")
        c.expect(r"Ready for binary \(ymodem\)", 10)
        c.s.timeout = None
        fd = c.s.fileno()
        r = subprocess.run(["sb", "-T", a.image], stdin=fd, stdout=fd)
        c.s.timeout = 0.02
        c.expect(r"\n=> ", 30)
        if r.returncode:
            c.note("ABORT: ymodem transfer failed. Type 'boot' to continue to Linux.")
            return 4
    out = c.cmd(f"md5sum {a.load_addr} ${{filesize}}")
    m = re.search(r"==>\s*([0-9a-f]{32})", out or "")
    if a.md5 and (not m or m.group(1) != a.md5.lower()):
        c.note(f"ABORT: md5 {m.group(1) if m else '?'} != expected {a.md5}. Type 'boot' for Linux.")
        return 5

    fdt = "${fdtcontroladdr}"
    if a.fdt_file:
        out = c.cmd(f"load {a.iface} {a.part} {a.fdt_addr} {a.fdt_file}", 60)
        if not out or "bytes read" not in out:
            c.note("ABORT: DTB load failed. Type 'boot' to continue to Linux.")
            return 4
        fdt = a.fdt_addr
    c.note("booti: from here the board runs Zephyr; a power cycle returns to Linux")
    mark = len(c.buf)
    c.send(f"booti {a.load_addr} - {fdt}\n")
    t0 = time.time()
    verdict = None
    quiet_since = None
    while time.time() - t0 < a.timeout:
        if c._rx():
            quiet_since = None
        tail = c.buf[mark:]
        if verdict is None:
            if re.search(r"\b\w+ PASS\b|xs_periodic done", tail):
                verdict = 0
            elif re.search(r"\b\w+ FAIL\b|FATAL|Bad Linux RISCV Image|>>> ZEPHYR FATAL", tail):
                verdict = 1
        if c.closed:
            break
        if "k3ap: rebooting" in tail:
            c.expect(r"U-Boot SPL|OpenSBI", 30)
            break
        if verdict is not None:
            quiet_since = quiet_since or time.time()
            if time.time() - quiet_since > 5 and "cold reboot via SBI SRST" not in tail:
                break
    c.note(f"verdict: {'PASS' if verdict == 0 else 'FAIL' if verdict == 1 else 'no marker (timeout)'}")
    return 0 if verdict == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
