# k3_ap: Zephyr on the SpacemiT K3 application cores, in place of Linux

Status (2026-11-28): built and tested on QEMU and Spike; **not yet run on the board**.
Running it needs someone on site with a serial console: see [DEPLOY.md](DEPLOY.md).

The board target is `k3_ap`; `k3_ap/k3_ap/qemu` and `k3_ap/k3_ap/spike` are model variants.
Zephyr runs in S-mode as an OpenSBI payload on all 16 harts:
- harts 0-7: X100, VLEN 256;
- harts 8-15: A100, VLEN 1024, IME.

U-Boot loads the image with `booti` from its prompt, the same way it loads Linux. Nothing in the
board's boot chain (SPL, OpenSBI, U-Boot, environment, flash) is modified.

## Feasibility (from source, upstream Zephyr main add26c0, 2026-11-28)

**S-mode under OpenSBI: yes, upstream.**
- `CONFIG_RISCV_S_MODE` + `CONFIG_RISCV_S_MODE_EXTERNAL_SBI` (arch/riscv/Kconfig) skip the M-mode
  boot and take a0 = hart id from the S-mode boot protocol.
- Supporting pieces:
  - IPIs: `RISCV_SMP_IPI_SBI` (sbi_send_ipi -> SSIP);
  - secondary harts: `PM_CPU_OPS_SBI` (drivers/pm_cpu_ops/pm_cpu_ops_sbi.c, SBI HSM hart_start);
  - timer: `riscv_supervisor_timer` (time CSR + SBI set_timer).
- Reference board: `qemu_riscv64/qemu_virt_riscv64/opensbi_smp`.
- The chipyard fork in zephyr-chipyard-sw (4.2.99, bfd185f) has none of this, so this target
  builds against upstream Zephyr.
- M-mode Zephyr replacing OpenSBI would need the `opensbi` NOR partition rewritten, or the SPL
  changed, and would lose:
  - RPMI/HSM through RT24 #0 (cluster power-up);
  - the SBI services.
  S-mode needs no reflash and fits U-Boot's `booti`.

**AIA: upstream IMSIC/APLIC drivers exist but are M-mode only.**
- They use `miselect/mireg/mtopei`, `RISCV_IRQ_MEXT`, and at most 5 IMSIC instances
  (drivers/interrupt_controller/intc_riscv_imsic.c).
- They cannot drive the K3's S-level IMSIC (0xe0400000) or APLIC (0xe0804000).
- Workaround used here: no external interrupts at all. Only hart-local interrupts are used:
  - STIP: SBI TIME, or Sstc `stimecmp` with `CONFIG_K3AP_TIMER_SSTC`;
  - SSIP: SBI IPI.
  The console is polled. Hello, SMP, vector and periodic-loop work need nothing more.
- Device interrupts (UART RX, mailboxes, Ethernet) would need an S-mode IMSIC driver
  (`siselect/sireg/stopei`, SEXT) plus APLIC MSI-mode domain setup. That is open work.

**SMP, 16 harts, two core types: works on QEMU.**
- Secondary harts start with SBI HSM `hart_start` at `__start`. On the K3, OpenSBI forwards
  this to RPMI on RT24 #0, which is how Linux brings up its 16 CPUs.
- Zephyr assumes the first hart to enter is `RV_BOOT_HART` (0). The K3's boot hart is 0 (Linux:
  "Booting Linux on hartid 0"; U-Boot is single-hart, `CONFIG_SMP` off).
- The entry hook (`soc/spacemit/k3_ap/entry.S`) also handles any other first hart: it starts
  hart 0 through HSM and stops itself. QEMU's OpenSBI picks a random boot hart, so the tests
  exercise this path.

**Vector and IME: one vector thread per hart.**
- Zephyr has no V context support. The kernel is built without V; vector code is compiled per
  file.
- A thread sets `sstatus.VS` itself (`k3ap_vector_enable()`, include/k3ap.h). Exceptions save and
  restore the interrupted thread's sstatus, so VS survives interrupts. ISRs leave the V registers
  alone.
- Rules: pin the thread, and do not block inside a vector section.
- `CONFIG_FPU` (unshared) gives every thread FS = Initial, which vector FP needs.
- IME (`smt.vmadot`, custom-1 opcode 0x2b) needs nothing beyond VS. It is checked with
  ModelBlaster's A100 GEMM kernel:
  - on Spike, with a functional IME model (tools/spike_ime);
  - on the board, by vec_ime.

**Console: K3 UART and SBI both supported.**
- ttyS0 = `serial@d4017000` (PXA/XScale 16550, reg-shift 2, 115200 set by U-Boot). It is driven
  by the polling driver shared with the RT24 target
  (platform/k3_rt24/drivers/serial/uart_spacemit_pxa.c). That driver sets only `IER.UUE` and
  leaves baud, clocks and pinmux alone.
- `CONFIG_K3AP_SBI_CONSOLE` sends output through SBI DBCN instead (the K3's OpenSBI advertises
  DBCN), i.e. OpenSBI's own driver for the same UART.
- An early marker `k3ap: entry hart NN` is always printed through DBCN before any Zephyr code
  runs.

## Layout

| path | content |
|---|---|
| `boards/spacemit/k3_ap/` | board: `k3_ap.dts` (real K3), `_qemu`, `_spike` variants, defconfigs |
| `dts/riscv/spacemit/k3_ap.dtsi` | 16 harts, 24 MHz timebase, UART; memory/AIA facts from the live FDT |
| `soc/spacemit/k3_ap/entry.S` | RISC-V Image header (booti) + `soc_reset_hook` (early marker, load-address check, boot-hart hand-off) |
| `soc/spacemit/k3_ap/soc.c` | SBI SRST power-off/reboot |
| `drivers/timer/k3ap_timer.c` | system timer: time CSR + SBI set_timer or Sstc stimecmp |
| `drivers/console/k3ap_sbi_console.c` | SBI DBCN console |
| `include/k3ap.h` | SBI helpers, `k3ap_vector_enable()`, `k3ap_test_exit()` |
| `tools/` | `check_image.py`, `run_qemu.sh`, `test_models.sh`, `make_bundle.sh`, `k3ap_console.py` (on-site U-Boot driver), `spike_ime/` (Spike IME model) |
| `../../samples/k3_ap/` | `hello_harts`, `smp_test`, `vec_ime`, `xs_periodic` |

## Memory map (real board)

- Image linked at 0x1_0220_0000 = U-Boot `ram_base` (0x1_0200_0000) + `text_offset` (0x20_0000).
  This is where booti put Linux (`/proc/iomem`).
- RAM region: 256 MiB.
- U-Boot loads the file at `kernel_addr_r` 0x1_4000_0000, and `booti` moves it into place.
- Everything below 0x1_0200_0000 is left alone: OpenSBI, mmode_resv*, the RT24 carve-outs.
- `check_image.py --ram-base 0x102000000` verifies the header. At run time the entry hook stops
  with `k3ap: FATAL image not at its link address` if booti put it elsewhere.

## Build

```sh
source /scratch/dima/k3_zephyr_ap/env.sh   # ZEPHYR_BASE = upstream Zephyr add26c0, SDK 1.0.0-beta1
scripts/build_k3_ap.sh samples/k3_ap/hello_harts            # real board -> build/.../zephyr/zephyr.bin
scripts/build_k3_ap.sh samples/k3_ap/hello_harts k3_ap/k3_ap/qemu
scripts/build_k3_ap.sh samples/k3_ap/vec_ime k3_ap build/vec -DMB_DIR=<ModelBlaster>
platform/k3_ap/tools/make_bundle.sh <out-dir>              # all on-site images + MANIFEST.txt
```

## Off-board tests

`platform/k3_ap/tools/test_models.sh <work-dir>` runs these checks:

| model | what is checked |
|---|---|
| QEMU 10.0.2 `virt,aia=aplic-imsic`, 16 harts, VLEN 1024, Sstc, QEMU's OpenSBI 1.5.1 | raw Image entry, random boot hart hand-off, all four samples, both timer modes, and the real-board link address (via ELF, 8 GiB) |
| SpacemiT U-Boot 2022.10 @289dc2b, the board's tree, built as `qemu-riscv64_smode` with the board's keyed autoboot (`s`, bootdelay 0) | the on-site script end to end: stop autoboot, `bdinfo` check, ext4 `load`, `md5sum`, `booti` ("Moving Image from 0x84000000 to 0x80200000"), PASS, SRST reboot |
| Spike + upstream OpenSBI v1.6 fw_jump, one hart, VLEN 1024, with `tools/spike_ime` | the full IME GEMM path of ModelBlaster's kernel against host golden CRCs |

Timing numbers from the models are not meaningful.
