/*
 * Resource table for the Linux k3-rproc driver.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <rt24_rpmsg.h>
#ifdef CONFIG_K3_RT24_RSC_TRACE
#include <rt24_shmem_log.h>
#endif

#define VIRTIO_ID_RPMSG_ 7
#define RPMSG_F_NS 0

#define RSC_NODE DT_CHOSEN(zephyr_ipc_rsc_table)
BUILD_ASSERT(sizeof(struct rt24_rsc_table) <= DT_REG_SIZE(RSC_NODE));

struct rt24_rsc_table rt24_rsc_table Z_GENERIC_SECTION(.resource_table) __aligned(8) = {
	.hdr = {
		.ver = 1,
		.num = IS_ENABLED(CONFIG_K3_RT24_RSC_TRACE) ? 2 : 1,
	},
	.offset = {
		offsetof(struct rt24_rsc_table, vdev),
		offsetof(struct rt24_rsc_table, trace),
	},
	.vdev = {
		.type = RSC_VDEV,
		.id = VIRTIO_ID_RPMSG_,
		.notifyid = 0,
		.dfeatures = 1u << RPMSG_F_NS,
		.gfeatures = 0,
		.config_len = 0,
		.status = 0,
		.num_of_vrings = RT24_VRING_COUNT,
	},
	/* da = ADDR_ANY: Linux allocates from vdev0vring0/1 and writes it back */
	.vring0 = {FW_RSC_U32_ADDR_ANY, CONFIG_K3_RT24_VRING_ALIGN, CONFIG_K3_RT24_VRING_NUM, 0, 0},
	.vring1 = {FW_RSC_U32_ADDR_ANY, CONFIG_K3_RT24_VRING_ALIGN, CONFIG_K3_RT24_VRING_NUM, 1, 0},
#ifdef CONFIG_K3_RT24_RSC_TRACE
	/* 32-bit da: Linux truncates carve-out da to u32 (rproc_mem_entry.da);
	 * the int offset in rproc_da_to_va makes 0x00dfd000 land in
	 * rcpu1_rsc_table (da 0x00dfc000). */
	.trace = {
		.type = RSC_TRACE,
		.da = (uint32_t)(DT_REG_ADDR(DT_CHOSEN(spacemit_rt24_log)) +
				 offsetof(struct rt24_log_hdr, buf)),
		.len = DT_REG_SIZE(DT_CHOSEN(spacemit_rt24_log)) - sizeof(struct rt24_log_hdr),
		.name = "rt24_log",
	},
#endif
};
