# Arduino VENTUNO Q application cores (QCS8275) Zephyr target

Out-of-tree Zephyr module: SoC `qcs8275` (family `qcom_ap`, series `qcs8300`), board
`ventuno_q/qcs8275` (the board, booted from GRUB at EL1 under Gunyah) and
`ventuno_q/qcs8275/qemu` (QEMU `virt` stand-in), an EFI loader (`efi/`) that wraps `zephyr.bin`
into `zephyr.efi`, a polled GENI UART driver and a GOP-framebuffer text console.

- CPUs: 4x Cortex-A78C (MPIDR 0x0-0x300) + 4x Cortex-A55 (0x10000-0x10300), one image for both
  (`-mcpu=cortex-a55`), SMP through PSCI CPU_ON over SMC; GICv3 at 0x17a00000 / 0x17a60000
  (stride 128 KiB); virtual arch timer PPI 11, 19.2 MHz. All from the running board's DT.
- Memory: 64 MiB region at 0xa_0000_0000 (image 60 MiB, boot-info page at +60 MiB);
  `boards/arduino/ventuno_q/overlays/base_c0000000.overlay` moves it to 0xc000_0000.
- Console: framebuffer UEFI's GOP left (geometry from the loader's boot-info page) and the GENI
  debug UART at 0x99c000 (Linux ttyMSM0, JCTL 1.8 V).
- Deploy: `DEPLOY.md` (not deployed yet).

Toolchain: Zephyr SDK 1.0.0-beta1 with `aarch64-zephyr-elf` and this repo's
`tools/patches/{generic,target}.cmake` copied into `<sdk>/cmake/zephyr/`; Zephyr = the
ucb-bar fork at the `west.yml` pin (4329bf61). On garden: `source /scratch/dima/ventuno/zephyr_ap/env.sh`.

    scripts/build_ventuno_ap.sh samples/ventuno_ap/hello_all                       # board image
    scripts/build_ventuno_ap.sh samples/ventuno_ap/hello_all ventuno_q/qcs8275/qemu # QEMU image
    XS_OS_DIR=<C454-fixed xs_os.h dir> scripts/test_ventuno_ap_all.sh <out>          # QEMU: edk2 -> GRUB -> loader -> Zephyr
    XS_OS_DIR=... scripts/build_ventuno_ap_deploy.sh <bundle>                         # board images, both bases, custom.cfg
