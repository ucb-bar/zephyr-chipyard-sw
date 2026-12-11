/*
 * K3 RT24 boot handshake with the SPL.
 * SPDX-License-Identifier: Apache-2.0
 *
 * The K3 SPL starts RT24 #1 from esos.itb (U-Boot drivers/remoteproc/k3-rproc.c,
 * k3_rproc_start: write 0 to RCPU_CORE0_BOOT_ENTRY_LO, release core 1, poll that
 * register for up to 6 s). The flash ESOS os1 answers by writing 1 there once
 * its init is done (ESOS drivers/rpmi/spacemit-rpmi.c, rt_hw_rpmi_init). Without
 * the answer the SPL only logs a failure after the timeout and continues.
 */
#include <zephyr/init.h>
#include <zephyr/kernel.h>

#define RCPU_CORE0_BOOT_ENTRY_LO 0xc088007cUL

static int k3_rt24_spl_sync(void)
{
	sys_write32(1, RCPU_CORE0_BOOT_ENTRY_LO);
	return 0;
}
SYS_INIT(k3_rt24_spl_sync, PRE_KERNEL_1, 0);
