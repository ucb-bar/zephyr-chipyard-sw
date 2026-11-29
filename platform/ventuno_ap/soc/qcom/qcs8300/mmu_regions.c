/*
 * Static MMU map for the QCS8275 application cores: the GIC (distributor + redistributors) and
 * the boot-info page the EFI loader leaves. The GENI UART is mapped by its driver; the GOP
 * framebuffer is mapped at run time from the boot info (drivers/console/zap_console.c).
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>
#include <zephyr/arch/arm64/arm_mmu.h>

static const struct arm_mmu_region mmu_regions[] = {
	MMU_REGION_FLAT_ENTRY("GICD", DT_REG_ADDR_BY_IDX(DT_NODELABEL(gic), 0),
			      DT_REG_SIZE_BY_IDX(DT_NODELABEL(gic), 0),
			      MT_DEVICE_nGnRnE | MT_P_RW_U_NA | MT_NS),
	MMU_REGION_FLAT_ENTRY("GICR", DT_REG_ADDR_BY_IDX(DT_NODELABEL(gic), 1),
			      DT_REG_SIZE_BY_IDX(DT_NODELABEL(gic), 1),
			      MT_DEVICE_nGnRnE | MT_P_RW_U_NA | MT_NS),
#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(zap_bootinfo))
	MMU_REGION_FLAT_ENTRY("bootinfo", DT_REG_ADDR(DT_NODELABEL(zap_bootinfo)),
			      DT_REG_SIZE(DT_NODELABEL(zap_bootinfo)),
			      MT_NORMAL | MT_P_RW_U_NA | MT_NS),
#endif
#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(zap_ramlog))
	MMU_REGION_FLAT_ENTRY("ramlog", DT_REG_ADDR(DT_NODELABEL(zap_ramlog)),
			      DT_REG_SIZE(DT_NODELABEL(zap_ramlog)),
			      MT_NORMAL | MT_P_RW_U_NA | MT_NS),
#endif
};

const struct arm_mmu_config mmu_config = {
	.num_regions = ARRAY_SIZE(mmu_regions),
	.mmu_regions = mmu_regions,
};
