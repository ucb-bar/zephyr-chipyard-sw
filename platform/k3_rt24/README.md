# SpacemiT K3 RT24 #1 (rcpu1) Zephyr target

Out-of-tree Zephyr module: SoC `k3_rt24`, board `k3_rt24` (the real core on the K3 Pico-ITX) and
`k3_rt24/k3_rt24/spike` (same image layout and hart id on Spike, for board-free checks), drivers
for the K3 mailbox (`spacemit,k3-mailbox`, MBOX API) and the PXA UART (polling), a
shared-memory console ring, and an rpmsg device-side glue (`lib/rt24_rpmsg`) with a resource
table the Linux `k3-rproc` driver can attach to.

Layout follows the board's Linux carve-outs (kernel 6.18.3-rt #1.0.1.4): image at
0x1_0080_0000 (5 MiB: rcpu1_runtime + rcpu1_heap), resource table at 0x1_00df_c000, log ring at
0x1_00df_d000, rpmsg buffers in vdev0buffer 0x1_00d0_0000, vrings in on-chip SRAM 0xc086c000 /
0xc086f000. RT24 #1 runs with mhartid 1; its private PLIC/CLINT sit at 0xe8000000 / 0xec000000.

    scripts/build_k3_rt24.sh samples/k3_rt24/hello_world            # board image
    scripts/build_k3_rt24.sh samples/k3_rt24/rpmsg_echo
    scripts/build_k3_rt24.sh samples/k3_rt24/xs_periodic k3_rt24 build/xs -DXS_OS_DIR=<ModelBlaster>/runtime/modelblaster_pool
    SPIKE=<spike> XS_OS_DIR=... scripts/test_k3_rt24_spike.sh       # board-free tests

Not loadable with the stock Linux driver: its start/stop are no-ops and OpenSBI protects the
image range from S-mode. Do not place the ELF in /lib/firmware. See the loading plan kept with
the K3 RT24 study (LOAD_PLAN.md) before running anything on the board.
