# Zephyr on the VENTUNO Q application cores: deploy plan

Status 2026-11-29: bundle v1 installed by the coordinator (Q226); on site, HDMI stays dark
before Linux (UEFI does not drive the ADV7535 bridge, so the GOP console is invisible) and a
blind `grub-reboot "zap>zap-hello"` did not come back in 7 min. v1's samples never reset (they
idle after the result), so a successful run also looks like that. v2 (this text) adds the RAM log,
automatic warm resets and a GRUB reboot fallback; see section 7. QEMU-tested only.

## 1. What boots, and how

```
power on -> XBL -> Gunyah (EL2) -> UEFI (EL1) -> shim -> GRUB 2.12-1ubuntu7.3
   default entry 0 "Ubuntu" ............................. Linux (unchanged)
   submenu "Zephyr on the application cores" (new, never default)
      chainloader /boot/zap/<sample>.efi
         zap-efi loader (EFI application): prints on the UEFI console, reads the GOP
         framebuffer, reserves its 64 MiB region with AllocatePages(AllocateAddress),
         waits 3 s ('q' = back to GRUB), copies Zephyr, ExitBootServices, MMU off, jump
            Zephyr at EL1 under Gunyah: 8 CPUs via PSCI CPU_ON (SMC), GICv3, virtual
            arch timer (19.2 MHz), text console on the GOP framebuffer (HDMI) and on the
            GENI debug UART (JCTL, 1.8 V)
```

Why `chainloader` and an EFI application, not a bare arm64 Image for GRUB's `linux`:
GRUB 2.12 on arm64-efi refuses non-PE kernels ("plain image kernel not supported"), and when it
accepts one it just calls the PE entry point under boot services, which is what `chainloader`
does without the Linux-specific initrd/command-line protocol. Running as an EFI application is
also the only way to read the GOP framebuffer (base, stride, pixel format) at boot, since the
board has no Linux `simple-framebuffer`/efifb record to copy it from. The image is still a valid
arm64 Image too (MZ + `ARM\x64` header, like Linux), so `linux /boot/zap/x.efi` works as well
(tested in QEMU) and QEMU `-kernel` boots it raw.

Secure Boot is disabled on this board (`mokutil --sb-state`: SecureBoot disabled, platform in
Setup Mode), so neither shim nor GRUB verifies the unsigned image.

What it never touches: XBL, Gunyah, UEFI, TZ, the `dtb_a/b`, `hyp_a/b`, `uefi_a/b`, `xbl_*` and
all other firmware partitions, the ESP (`/boot/efi`), UEFI variables / BootOrder, `grub.cfg`,
`grubenv`, `/etc/default/grub`. The loader writes RAM only inside the region UEFI grants it
(`AllocatePages(AllocateAddress)`), and returns to GRUB without writing anything if any page is
in use. Zephyr writes: its own region, the GOP framebuffer, the GIC (virtualised by Gunyah), its
own arch timer, and the debug UART's TX FIFO. No PMIC, clock, or storage access.

## 2. Images

Build (garden):

```
source /scratch/dima/ventuno/zephyr_ap/env.sh
cd /scratch/dima/ventuno/zephyr_ap/zcs
XS_OS_DIR=/scratch2/dima/k3_rt24/esos_build/xs_os_fix scripts/build_ventuno_ap_deploy.sh /scratch/dima/ventuno/zephyr_ap/deploy
```

`deploy/zap/` then holds, per sample, `<s>.efi` (Zephyr region at 0xa_0000_0000, the start of
the Linux System RAM block a00000000-bffffffff) and `<s>_c0.efi` (0xc000_0000, block
c0000000-cfffffff), plus `custom.cfg` and `SHA256SUMS`.

| sample | shows | pass line on screen |
|---|---|---|
| hello_all | each of the 8 CPUs prints MPIDR / MIDR / core kind in its own colour | `hello_all: cpus seen mask 0xff (PASS)` |
| smp_test | atomics and spinlock from all CPUs, cross-CPU semaphore round trip per CPU, per-CPU k_msleep overshoot, pinning | `smp_test: PASS (0 failures)` |
| neon_smoke | ModelBlaster int8 SDOT 8x12 micro-kernels (A78C and A55 schedules, neon-a78 3c8968fe) on every CPU vs scalar reference and host golden hashes, GOPS per CPU | `neon_smoke: PASS` |
| xs_periodic | xs_os 1 kHz loop (C454-fixed `xs_os_sleep_until`) on cpu 2 + cpu 1 (A78C) and cpu 5 (A55), 20000 releases, lateness min/mean/p99/max + histogram, live max on the status line | `sleep_until origin check ok` and the lateness lines |

## 3. Install on the board (needs Dima's OK; no reboot involved)

From garden, under the board lock (two new paths only: `/boot/zap/`, `/boot/grub/custom.cfg`):

```
B=/scratch/dima/ventuno/zephyr_ap/deploy
scp -P 22624 -i ~/.ssh/ventuno_q -r $B/zap $B/custom.cfg $B/SHA256SUMS arduino@127.0.0.1:/home/arduino/vq/zap_stage/
/scratch/dima/ventuno/scripts/vq_lock.sh zap_install 'cd /home/arduino/vq/zap_stage && sha256sum -c SHA256SUMS && test ! -e /boot/grub/custom.cfg && sudo install -d -m 755 /boot/zap && sudo install -m 644 zap/*.efi /boot/zap/ && sudo install -m 644 custom.cfg /boot/grub/custom.cfg && ls -la /boot/zap /boot/grub/custom.cfg && grep -nE "set default|timeout" /boot/grub/grub.cfg | head'
```

Checks before going to the board (all read-only):
- `/boot/grub/grub.cfg` still has `set default="0"`, `timeout_style=menu`, `timeout=3`. If a kernel
  update re-ran update-grub with `/etc/default/grub` (`GRUB_TIMEOUT_STYLE=hidden`,
  `GRUB_TIMEOUT=0`), the menu is hidden: hold Shift / tap Esc during boot to show it.
- `grub-script-check /boot/grub/custom.cfg` passes.
- `/boot/grub/grubenv` has no `next_entry` / `saved_entry`.

Uninstall (restores the board exactly): `sudo rm -r /boot/zap /boot/grub/custom.cfg`.

## 4. On-site checklist

Bring: HDMI monitor + cable, USB keyboard, the barrel PSU already on the board. Optional: a
**1.8 V** USB-UART on JCTL (pin 1 GND, pin 4 = board TX, pin 6 = board RX; never a 3.3 V
adapter, never anything on pin 9 or 10), 115200 8N1. Optional: phone camera for the screen.

0. **Go / no-go for HDMI** (with Linux): power-cycle the board with HDMI and keyboard attached.
   Expected: UEFI splash, then the GRUB menu for 3 s. Press an arrow key: the countdown must
   stop. Record which of these happen:
   - nothing on HDMI until the Linux desktop: UEFI has no GOP on HDMI. Zephyr then runs without
     the screen; output only on the JCTL UART (bring the 1.8 V adapter), or stop here;
   - menu visible but keys do nothing: the USB-A ports sit behind a PCIe USB controller
     (TUSB7340) that UEFI may not drive. Try the keyboard on the USB-C port through a hub/adapter.
     If no port works in GRUB, stop (selecting a non-default entry without a keyboard needs
     `grub-reboot`, a one-shot grubenv write, which is Dima's call).
   Let it boot Linux (Enter on "Ubuntu" or wait).
1. Optional: in the GRUB menu, "Zephyr ..." > "GRUB: show GOP modes" prints the framebuffer
   address and modes; photo it, Esc back.
2. "Zephyr ..." > "Zephyr hello_all". Watch for, in order:
   - `zap-efi ventuno_q/qcs8275: Zephyr loader ...`, the `EL1 MPIDR ... CNTFRQ 19200000` line,
     `GOP: mode ... fb 0x...`;
   - `Starting Zephyr in 3 s` (press `q` to go back to GRUB);
   - `zap-efi: ExitBootServices and jump`, then a **red** square (loader done) and a **yellow**
     square (Zephyr C code reached, MMU still off) in the top-right corner;
   - the screen clears to dark blue-black with a green banner (`Zephyr ... on VENTUNO Q | EL1 |
     WxH fb BGRX`), the `[zap] loader ...` report, `*** Booting Zephyr OS ***`,
     `Secondary CPU core 1..7 ... is up`, eight coloured hello lines, and a blue status line at
     the bottom `hello_all: PASS, all CPUs`.
3. Power-cycle (unplug the barrel jack 5 s). Do not use the power button's long press semantics
   untested; the barrel is the reference. The board comes back in Linux (default entry), the
   tunnel returns. Repeat 2 with smp_test, neon_smoke, xs_periodic (xs_periodic runs ~22 s;
   leave it until the final status line). Photograph each final screen.
4. Afterwards from garden: `ssh ventunoq uptime` to confirm Linux is back.

How to read a failure on HDMI:

| what is on the screen | meaning | next |
|---|---|---|
| `cannot reserve the Zephyr region` + a memory map list | UEFI uses part of 0xa_0000_0000 + 64 MiB | photo the list; any key returns to GRUB; use the `alternate base` entries |
| `GOP: none` or `not usable` | no linear framebuffer | Zephyr still runs; output only on the JCTL UART |
| loader text, no squares, stuck | ExitBootServices returned and the jump or MMU-off failed | photo; power-cycle |
| red square only | Zephyr never reached C (entry, stack, PSCI/EL issue) | photo; power-cycle |
| red + yellow, nothing else | died between z_prep_c and the console (MMU set-up, framebuffer mapping) | photo; power-cycle |
| banner, then `FATAL` / `ESR` lines | Zephyr exception (likely a GIC or PSCI access Gunyah refuses) | photo the ESR/ELR/FAR lines |
| stops after `Secondary CPU core N` | PSCI CPU_ON of the next MPIDR failed or hung | photo |
| board resets on its own after ~10 min | systemd's `RebootWatchdogUSec=10min` (if the run started with `systemctl reboot`) or the Gunyah VM watchdog; a cold power cycle before the Zephyr boot avoids the first | note the time |

## 5. Recovery, in order

1. Power-cycle (barrel jack). GRUB's default is untouched, so the board boots Linux with no key
   press. This covers every Zephyr hang.
2. If Linux itself does not come back (not expected: nothing on disk changed except the two new
   paths): at the GRUB menu pick "Advanced options for Ubuntu" > recovery mode, or `e` on the
   Ubuntu entry. GRUB cannot delete files; to remove the Zephyr entries, boot Linux and run the
   uninstall line in section 3.
3. Last resort, erases the board (ask Dima first): EDL. Unplug everything, jumper JCTL pin 1 (GND)
   to pin 2 (FORCED_USB_BOOT_N), barrel power, USB-C to a laptop, `arduino-flasher-cli flash
   ventunoq` (Arduino Flasher CLI >= 0.5.4; Linux hosts need the udev rule for 05c6 and dialout).
   Then redo the bring-up (docs/handoff/ventuno_q_bringup.md in the dissertation repo).

## 6. Known risks (what QEMU could not check)

- **HDMI under UEFI.** HDMI is an ADV7535 DSI-to-HDMI bridge. Whether this UEFI drives it (GOP
  with a linear framebuffer) is unknown: no Linux boot on record had an efifb/simpledrm
  framebuffer. Step 0 decides it.
- **USB keyboard in GRUB** (USB-A behind a PCIe USB 3 controller). Step 0.
- **Gunyah's virtual GIC.** Zephyr's GICv3 driver writes GICR_WAKER and, if GICR_IIDR reports a
  GIC-600 or later, GICR_PWRR; it routes all 988 SPIs and the 992 extended SPIs. Linux does the
  same under Gunyah, but a register Gunyah does not emulate would fault. The console starts
  before the GIC so a fault is printed.
- **PSCI CPU_ON into a Zephyr entry point** (Gunyah's vPSCI). Linux uses the same call; the
  MPIDRs are Linux's (0x0-0x300 A78C, 0x10000-0x10300 A55).
- **Gunyah VM watchdog** (`gh-watchdog` driver present in the kernel): if Gunyah arms a watchdog
  for the HLOS VM that Linux normally pets, a long Zephyr run may be reset. Linux's APSS
  watchdog (qcom_wdt) is inactive.
- **GENI UART after ExitBootServices.** Linux earlycon uses it before any clock driver, so it
  should be clocked; every wait in the driver times out and the port is dropped after three
  timeouts, so the console cannot hang on it.
- Timing numbers in QEMU (TCG) are meaningless; lateness and GOPS are only real on the board.

## 7. Blind runs: RAM log and automatic resets (v2)

Without a screen, every way out of a run ends in a reset back to Linux, and every stage leaves a
record in DRAM that Linux reads after the reboot.

- Log region: 2 MiB right above the Zephyr region, 0xa_0400_0000 (`*_c0` images: 0xc400_0000),
  inside the same Linux "System RAM" block. The loader reserves it with
  AllocatePages(AllocateAddress) before writing; if UEFI uses it, the run continues without a log.
  No ramoops/pstore RAM region exists in the board DT (checked), so there is no reserved node to
  borrow, and adding one is a DT change. Linux does not reserve this region: its contents survive
  only if (a) the reset keeps DRAM (warm reset; a power cycle erases it) and (b) Linux has not
  allocated those pages before the reader runs. `zap_dram_retention.py` measures both from Linux;
  the reader's `--pageflags` reports how many log pages Linux holds, and every record has a
  checksum.
- Records (include/zap_ramlog.h): LOADER_ENTRY (GRUB reached the loader), LOADER_GOP,
  LOADER_REGION_OK / _FAIL, LOADER_EBS_OK / _FAIL, LOADER_JUMP, Z_EARLY_C (z_prep_c, MMU off),
  Z_CONSOLE, Z_GIC_UP, Z_KERNEL_UP, Z_CPU_ONLINE per CPU, Z_MAIN, TEST values, RESULT, Z_FATAL
  (+PC), Z_WATCHDOG, RESET_REQ / RESET_FAIL. Each is written with DC CIVAC + DSB SY; the loader
  also cleans and invalidates the whole region before the MMU-off jump.
- Resets: the sample's end (result + 10 s), a fatal exception (3 s) and a 120 s watchdog thread
  all do PSCI SYSTEM_RESET2 (warm) and fall back to SYSTEM_RESET. The loader warm-resets through
  UEFI ResetSystem when the region check or ExitBootServices fails (5 s, any key = back to
  GRUB). In custom.cfg every entry is `if chainloader ...; then boot; fi; echo; sleep 5; reboot`,
  so a missing/bad image or a loader that returns does not stop at "Press any key".
  Not covered: a hang that stops the timer interrupt before the watchdog fires; then only a
  power cycle (log lost) or a warm reset from JCTL pin 8 (RESIN_N, open drain to GND) helps.
- Read after the board is back (read-only; System RAM is not readable through /dev/mem here, the
  reader uses /proc/kcore):
  `sudo python3 /home/arduino/vq/zap_stage_*/tools/zap_ramlog_read.py --pageflags` (both bases;
  `--all` prints earlier runs still in the ring).

One-shot procedure (coordinator + Dima; garden side has `zap_board_install.sh`):
1. `zap_board_install.sh check <bundle>` (read-only) and, if needed, `install <bundle>`.
2. Optional, once: `sudo python3 tools/zap_dram_retention.py write &` then `sudo systemctl reboot`,
   then `sudo python3 tools/zap_dram_retention.py check`: tells whether DRAM survives Linux's
   PSCI reboot and how much of it Linux reuses early.
3. `sudo grub-reboot "zap>zap-hello"` and `sudo systemctl reboot`. Expected back in Linux after
   about boot time + 3 s (loader prompt) + run (hello ~1 s) + 10 s, i.e. a normal reboot plus
   ~15 s; watchdog worst case +120 s.
4. Read the log first thing after SSH returns.

QEMU rehearsal of all of this (edk2 + the board's GRUB 2.12-1ubuntu7.3, board-shaped grub.cfg
with the 00_header next_entry logic, grubenv written by grub-editenv, QEMU system reset keeping
RAM, log dumped with pmemsave): `scripts/test_ventuno_ap_oneshot.sh`. Passed for: normal run,
fatal exception, region refused by UEFI (loader warm reset), watchdog expiry, missing image
(GRUB fallback reboot).

## 8. MCU board watchdog heartbeat (C504, 2026-11-29)

`lib/zap_mcu_hb.c` (CONFIG_ZAP_MCU_HEARTBEAT, default y) keeps the STM32H5 board watchdog fed
while a one-shot runs. Linux arms the watchdog; before a one-shot reboot, run
`sudo vq_wdog_ctl oneshot 180`, which keeps it armed through the shutdown.

What the image sends on TLMM GPIO_42 (MCU PG11):
- an edge every 500 ms, from a 10 ms timer interrupt;
- stage codes, which the MCU appends to its flash log (`vq_wdog_ctl log`).

| code | meaning |
|---|---|
| 2 | kernel up |
| 3 | main |
| 4 | PASS |
| 5 | FAIL |
| 6 | fatal |
| 7 | zap watchdog |
| 8 | reset requested (sent synchronously before PSCI reset) |

If the image hangs with its timer stopped, the MCU power-cycles the board back to Linux after the
one-shot timeout, and the last stage stays in the MCU log.

The heartbeat is active only on the board: it checks for a 19.2 MHz counter and an A78C/A55 MIDR.
QEMU (cortex-a76) prints `MCU heartbeat: off`.

- QEMU regression with the heartbeat code: all four samples PASS (qemu_runs/all_hb).
- Bundle: /scratch/dima/ventuno/zephyr_ap/deploy_hb, staged on the board in
  /home/arduino/vq/zap_stage_hb. It is NOT installed in /boot/zap.
- Not run on the board yet: the TLMM write from EL1 under Gunyah is untested.
