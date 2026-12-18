# DEPLOY: booting Zephyr on the K3 application cores (on-site procedure)

Status: **prepared, not run.** Dima, 2026-11-28: "Let's prep the zephyr alone on the board then,
but save it to when we have physical access to the board."

This procedure boots a Zephyr image instead of Linux for one boot only. It only types commands at
the U-Boot prompt; nothing is saved. The next reboot or power cycle boots Linux exactly as before.

You need to be on site for two reasons:
- U-Boot can only be interrupted from the serial console. The garden CH341 is disconnected.
- If an image hangs, the only way out is a power cycle.

Background and design: [README.md](README.md). Board facts below come from read-only reads on
2026-11-28: the live FDT, `/proc/iomem`, `/proc/cmdline`, `/boot`, dmesg, `lsblk`, and the U-Boot
env and binary in the NOR backup (`/scratch2/dima/k3_rt24/nor_backup_20261128/`).
Copies: `/scratch/dima/k3_zephyr_ap/board_ro/`.

## 0. What never changes (and why the default boot stays Linux)

| boot-chain piece | touched? | evidence |
|---|---|---|
| SPI NOR (bootinfo, fsbl, env, esos, opensbi, uboot) | no writes | U-Boot is only used interactively; no `sf`, `mtd`, `saveenv` or `env save` |
| U-Boot environment | no `setenv` + save. The only command that sets a variable is `load`, which sets `filesize` in RAM | `bootcmd=run autoboot` / `nor_boot` stay as stored (env in NOR mtd3) |
| `/boot/env_k3.txt` | no | still selects `vmlinuz-6.18.3-rt`, `initrd.img-6.18.3-rt`, `spacemit/6.18.3-rt` |
| ESP (sda1, vfat) | no | `nor_boot` boots GRUB only if `EFI/BOOT/BOOTRISCV64.EFI` exists there. Never create it |
| bootfs (sda2, ext4, `/boot`) | **one new directory**, `/boot/zephyr_k3ap/` (images + MANIFEST) | no default-boot script references it. `rm -r /boot/zephyr_k3ap` undoes it |
| RT24 #0 / #1 firmware (esos.itb = probe3) | no | the SPL reloads it at every cold boot |

The entry banner and the image itself:
- `bootdelay=0`, so without a key press U-Boot runs `bootcmd` and boots Linux.
- The Zephyr images end with an SBI SRST cold reboot 60 s after their test finishes. A reboot
  goes through the SPL and the stored `bootcmd`, i.e. Linux.

## 1. Before going on site (remote, while Linux runs)

### 1a. Build the bundle (garden; no board access)

```sh
source /scratch/dima/k3_zephyr_ap/env.sh
cd /scratch/dima/k3_zephyr_ap/zcs
platform/k3_ap/tools/make_bundle.sh /scratch/dima/k3_zephyr_ap/deploy/bundle   # prints MANIFEST.txt
```

| image | what it does | runs for |
|---|---|---|
| `k3ap_hello.bin` | SBI info, HSM state of all harts, one hello per CPU with a 100 ms timer check; UART console | ~1 s |
| `k3ap_hello_sbicon.bin` | same, console through SBI DBCN (fallback if the direct UART stays silent) | ~1 s |
| `k3ap_hello_1cpu.bin` | same, one CPU, no SMP, SBI console (fallback if secondary bring-up hangs) | ~1 s |
| `k3ap_smp.bin` | spinlock/atomic counts on 16 CPUs, cross-CPU wake-up latency, cache-line ping-pong cpu 0 <-> k | ~3 s |
| `k3ap_vec.bin` | on cpu 8 (A100): RVV check, raw vmadot tile, ModelBlaster A100 GEMM x3 vs golden CRCs + timing | ~1 s |
| `k3ap_xs_sbi.bin` | xs_os.h periodic loop, 1 ms x 5000 x 2 phases, cpus 0, 1, 8; timer via SBI set_timer | ~11 s |
| `k3ap_xs_sstc.bin` | same, timer via Sstc stimecmp | ~11 s |
| `k3ap_xs_all_sstc.bin` | same on all 16 harts at once | ~11 s |
| `vec_ime_linux` | Linux binary: the same GEMM cases under Linux (pre-flight 1c) | <1 s |

Golden CRCs: `0x2ecdf293` (rvv_small_m8_k64_n96_tb0), `0x0fdb7c49` (ime_m64_k256_n64_tb0),
`0x2ac77482` (ime_m96_k200_n72_tb1).
- Source: host scalar oracle (`samples/k3_ap/vec_ime/host/golden.c`).
- The Spike IME model reproduces all three.

### 1b. Stage the images on bootfs (needs Dima's OK: writes files to /boot)

```sh
B=/scratch/dima/k3_zephyr_ap/deploy/bundle
ssh root@10.0.3.2 'mkdir -p /boot/zephyr_k3ap'
scp $B/k3ap_*.bin $B/MANIFEST.txt root@10.0.3.2:/boot/zephyr_k3ap/
ssh root@10.0.3.2 'cd /boot/zephyr_k3ap && md5sum k3ap_*.bin && sync && df -h /boot && cat /boot/env_k3.txt'
```
Then:
- Compare the md5s with MANIFEST.txt.
- `/boot` has about 90 MB free; the bundle is under 1 MB.
- `env_k3.txt` must be unchanged.

### 1c. Linux pre-flight on hardware (optional, under the board lock, ~1 s)

This confirms the golden CRCs on the A100 under Linux before anything Zephyr-side runs:
```sh
scp $B/vec_ime_linux root@10.0.3.2:/root/dima_k3_zephyr_ap/
/scratch2/dima/mb_k3_ports/k3lock.sh k3ap_vec_linux 'taskset -c 8 /root/dima_k3_zephyr_ap/vec_ime_linux'
cat /scratch2/dima/mb_k3_ports/logs/k3ap_vec_linux.log     # expect 3x "ok", "RESULT vec_ime_linux PASS"
```

### 1d. Book the board

The session takes Linux down for 10-30 minutes. Do these first:
- Tell the other agents. Kernel passes use `/root/dima_k3.lock`, which disappears with Linux.
- On garden, hold the session queue so `k3lock.sh` callers wait instead of failing:
  `flock /scratch2/dima/mb_k3_ports/.board_queue sleep 3600 &`. Kill it by PID afterwards.
- Make sure nothing is mid-run:
  `ssh root@10.0.3.2 'pgrep -fa "flock /root/dima_k3"'` should be empty.

## 2. On site

### 2a. Serial console

- Connect the USB-UART (the garden CH341, 3.3 V TTL) to the Pico-ITX debug UART. This is
  ttyS0 = `serial@d4017000`, the `console=ttyS0,115200` of the Linux cmdline.
- Wiring: GND, adapter RX <- board TX, adapter TX -> board RX.
- Settings: 115200 8N1, no flow control.
- On garden, find the port under `/dev/serial/by-id/` (QinHeng `1a86:7523` / CH340/CH341).
  **Do not open the other ttyUSB ports** (FPGA/U250/ESP consoles).
- Check that the console works: `screen /dev/serial/by-id/usb-1a86_... 115200`, press Enter, and
  look for a Linux login prompt. Quit screen (Ctrl-A k) before running the script.

### 2b. Boot one image (scripted)

```sh
P=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0        # adjust
T=/scratch/dima/k3_zephyr_ap/zcs/platform/k3_ap/tools
B=/scratch/dima/k3_zephyr_ap/deploy/bundle
L=/scratch/dima/k3_zephyr_ap/deploy/logs; mkdir -p $L
md5() { awk -v f=$1 '$1==f {print $3}' $B/MANIFEST.txt; }
python3 $T/k3ap_console.py --port $P --image k3ap_hello.bin --md5 $(md5 k3ap_hello.bin) \
    --log $L/hello.log --timeout 120
# while it prints "power-cycle the K3 now": reboot the board
#   ssh root@10.0.3.2 systemctl reboot        (clean), or press reset/power
```

What the script does:
- Sends `s` every 20 ms until the `=> ` prompt appears. U-Boot has `CONFIG_AUTOBOOT_KEYED`,
  stop string `s`, `bootdelay=0` (prompt text "Autoboot in 0 seconds").
- Then types:
  ```
  bdinfo                                   # must show DRAM bank 0 start = 0x102000000, else abort
  scsi scan
  load scsi 0:2 0x140000000 /zephyr_k3ap/k3ap_hello.bin
  md5sum 0x140000000 ${filesize}           # must equal MANIFEST, else abort
  booti 0x140000000 - ${fdtcontroladdr}
  ```
- Logs everything until a `PASS`/`FAIL` line and the reboot.
- On any abort it leaves you at the prompt. Type `boot` to continue to Linux.

Suggested order (each image ends in a cold reboot -> Linux, so rerun the script for the next):
1. `k3ap_hello.bin`;
2. `k3ap_smp.bin`;
3. `k3ap_vec.bin`;
4. `k3ap_xs_sbi.bin`;
5. `k3ap_xs_sstc.bin`;
6. `k3ap_xs_all_sstc.bin`.

Let Linux finish booting between runs, about 35-40 s to SSH. That gives a free check that the
default boot is intact.

### 2c. The same by hand (if the script is not usable)

1. Open the console (`screen $P 115200`).
2. Reboot the board and hold or tap `s` until `=>` appears.
3. Type the five commands above.
4. To pass the Linux DTB instead of U-Boot's own:
   `load scsi 0:2 0x138000000 spacemit/6.18.3-rt/k3-pico-itx.dtb` and then
   `booti 0x140000000 - 0x138000000` (script: `--fdt-file spacemit/6.18.3-rt/k3-pico-itx.dtb`).
   Use this if booti stops with "FDT creation failed! hanging".
5. No-disk alternative: `loady 0x140000000` plus a ymodem send of the .bin. Needs `lrzsz` (`sb`)
   on garden, or the operator's terminal program. Script: `--source ymodem --image <local path>`.

## 3. What to watch on the console

Normal sequence:

```
U-Boot SPL 2022.10 (Jun 13 2026 ...)            SPL, loads esos.itb (RT24s), OpenSBI, U-Boot
OpenSBI ...                                     banner (OpenSBI 1.6, SBI 2.0), Boot HART 0
U-Boot 2022.10 ...
Autoboot in 0 seconds                           <- the script's 's' lands here
=> bdinfo ...  -> start = 0x0000000102000000
=> load ...    NNNNN bytes read
=> md5sum ...  ==> <md5 from MANIFEST>
=> booti ...
Moving Image from 0x140000000 to 0x102200000, end=...
## Flattened Device Tree blob at ...
Starting kernel ...
k3ap: entry hart 00                             <- our first instructions (SBI DBCN), before Zephyr
*** Booting Zephyr OS build add26c03d61f ***    <- Zephyr console (direct UART)
k3ap hello_harts on k3_ap/k3_ap
SBI spec 2.0, impl id 1 version 0x10006; mvendorid 0x710 marchid 0x8000000058000002 ...
SBI ext: TIME 1 IPI 1 HSM 1 DBCN 1; entry hart 0, boot hart 0, timebase 24000000 Hz, ...
CPUs online in Zephyr: 16
  cpu 0 = hart 0, HSM status 0 ... cpu 15 = hart 15, HSM status 0
hello from cpu N (hart N): k_msleep(100) = ~2400000 time ticks (~100000 us)    x16
hello_harts PASS
k3ap: test done (status 0); cold reboot via SBI SRST in 60 s -> default boot (Linux)
k3ap: rebooting
U-Boot SPL ...                                  -> Linux boots by itself
```

Failure signatures:

| symptom | likely cause | next step |
|---|---|---|
| no `=>` prompt, Linux boots | `s` arrived too late (bootdelay 0) | rerun; start the script before rebooting; hold `s` by hand |
| `ABORT: DRAM bank 0 start ...` | U-Boot `ram_base` is not 0x1_0200_0000, so booti would move the image elsewhere | `boot` (Linux). Rebuild with the shown base: board DTS `sram0` + `CONFIG_K3AP_IMAGE_TEXT_OFFSET` |
| `Bad Linux RISCV Image magic!` | wrong file, or the load failed | check md5; `boot` |
| `FDT creation failed! hanging...` | booti could not fix up U-Boot's control FDT | power-cycle; next time use `--fdt-file` (2c) |
| nothing after `Starting kernel ...` | trap before the entry hook, or DBCN missing | power-cycle; try `k3ap_hello_sbicon.bin` |
| `k3ap: FATAL image not at its link address` | booti relocation differs from the link address | power-cycle; record the `Moving Image` line |
| `k3ap: entry hart 00`, then silence | direct UART driver (PXA IER.UUE / clock after U-Boot's device removal) | power-cycle; `k3ap_hello_sbicon.bin` |
| Zephyr banner, then a stop at or before "CPUs online" | SBI HSM hart_start of a secondary (RPMI via RT24 #0) did not complete | power-cycle; `k3ap_hello_1cpu.bin` |
| `>>> ZEPHYR FATAL ERROR` with `mcause 2` in vec | illegal instruction: VS off, or IME not on this hart | record mepc/mtval; check the thread is on cpu 8-15 |
| hang during xs_all | thermal or clock; the fan is not driven without Linux | power-cycle; run the 3-hart images only |

Record these from the logs for the tracker:
- the HSM status line;
- the `k_msleep(100)` ticks (24 MHz expected);
- smp_test wake-up and ping-pong tables (cross-cluster vs same-cluster);
- vec GEMM ns/call (compare with Linux `vec_ime_linux`);
- xs lateness tables (sbi vs sstc, 3 harts vs 16).

## 4. Getting back to Linux

- **Normally automatic.** Each image cold-reboots 60 s after its test ends. U-Boot then runs
  the stored `bootcmd`, so Linux comes up with nobody touching the board.
- **At the U-Boot prompt** (aborted run): type `boot`. That runs the stored `bootcmd`, the
  normal Linux path. `reset` also works.
- **Image hung**: power cycle. The SPL reloads everything from NOR, U-Boot autoboots
  (bootdelay 0) and Linux starts. Nothing persistent was changed.

Afterwards, check from garden:
```sh
ssh root@10.0.3.2 'uname -a; cat /proc/cmdline; cat /sys/class/remoteproc/remoteproc0/state; ls /dev/rpmsg*; nproc'
```
Expect:
- `6.18.3-rt`;
- the same cmdline (root=PARTUUID=e9ccc4a2-..., boot_mode=nor);
- remoteproc `attached`, `/dev/rpmsg0` (rt24_probe still on RT24 #1);
- 16 CPUs.

Then release the board queue (kill the flock by PID). Optionally remove the images:
`ssh root@10.0.3.2 rm -r /boot/zephyr_k3ap`.

## 5. Risks

1. **Missing the U-Boot window.** `bootdelay=0` gives one `tstc()` check. The script sends `s`
   every 20 ms from before the reset. Worst case Linux boots and you retry; nothing breaks.
2. **No serial log if the console is wrong.** The early DBCN marker and the SBI-console
   fallback image cover a dead direct-UART driver. A wrongly wired adapter shows nothing at all,
   so check it against the Linux login first (2a).
3. **HSM/RPMI bring-up.** On the K3, OpenSBI powers secondary clusters through RT24 #0 (RPMI).
   This is the same path Linux uses, but it has never been exercised with another payload. A
   stall leaves Zephyr waiting in `arch_cpu_start`; use the 1-CPU image. RT24 #0 is not touched.
4. **Thermal and clocks.** Without Linux there is no cpufreq, thermal governor or fan control.
   Linux runs X100 at 2.2 GHz and A100 at 1.8 GHz at 60-65 C. Runs are short (<15 s busy) and
   each image reboots after 60 s. Do not leave an image running.
5. **Unknown frequencies.** Core clocks are whatever U-Boot left. Report timings in time-CSR
   ticks (24 MHz), and treat ns/call as "at U-Boot's clock".
6. **booti FDT fix-up.** `${fdtcontroladdr}` worked with the same U-Boot code in QEMU. If the
   K3's board fix-ups object, use the Linux DTB (`--fdt-file`).
7. **SRST cold reboot.** Linux reboots through the same SBI call. If it returns,
   `k3ap: SRST reboot returned; power-cycle the board` is printed. Power-cycle.
8. **Other users of the board** lose Linux for the session (1d). Audio DMA (RT24 #1) is already
   gone with probe3. Suspend stays masked.
9. **Untested on hardware so far.** Everything the models cannot show:
   - K3 HSM;
   - the PXA UART after U-Boot's device removal;
   - Sstc STCE in the K3's OpenSBI;
   - IME on the A100 under Zephyr;
   - real latencies.
   Each has its own image or fallback.

## 6. After the session

- Copy `/scratch/dima/k3_zephyr_ap/deploy/logs/*` next to the bundle.
- Update the tracker row (docs/TODO_gaps.md) and this file's status line.
- The cross-domain numbers (xs lateness under Zephyr on the AP vs RT24 #1, and vs Linux) belong
  with the XPU-RT results. Hardware runs only, per the FPGA/HW-traces rule.
