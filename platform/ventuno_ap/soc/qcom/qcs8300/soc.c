/*
 * QCS8275 SoC hooks.
 *
 * soc_prep_hook runs first thing in z_prep_c, with the MMU and D-cache still off, before .bss is
 * cleared: it paints boot-progress square 1 (yellow) next to the loader's square 0 (red) in the
 * GOP framebuffer, so a stalled boot on HDMI shows whether Zephyr's C code was reached. Uses only
 * the boot-info page (cleaned to memory by the loader) and aligned 32-bit stores.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/devicetree.h>
#include <zephyr/platform/hooks.h>
#include "zap_bootinfo.h"
#include "zap_ramlog.h"

#define BI_NODE DT_NODELABEL(zap_bootinfo)

void soc_prep_hook(void)
{
#if DT_NODE_HAS_STATUS_OKAY(BI_NODE)
	const volatile struct zap_bootinfo *bi =
		(const volatile struct zap_bootinfo *)DT_REG_ADDR(BI_NODE);

	if (bi->magic != ZAP_BOOTINFO_MAGIC) {
		return;
	}
#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(zap_ramlog))
	if ((bi->flags & ZAP_BI_LOG_OK) && bi->log_base == DT_REG_ADDR(DT_NODELABEL(zap_ramlog))) {
		uint64_t el;

		__asm__ volatile("mrs %0, CurrentEL" : "=r"(el));
		/* MMU off, single CPU: plain writer, Device-memory-safe stores */
		zap_rl_put((volatile struct zap_rl_hdr *)DT_REG_ADDR(DT_NODELABEL(zap_ramlog)),
			   ZAP_RL_Z_EARLY_C, 0, el >> 2);
	}
#endif
	if (!(bi->flags & ZAP_BI_FB_VALID) ||
	    bi->fb_width < 200 || bi->fb_format == ZAP_FB_MASK) {
		return;
	}
	/* yellow is the same in RGBX and BGRX except for the red/blue swap: 0xffd020 */
	uint32_t p = bi->fb_format == ZAP_FB_RGBX ? 0x0020d0ffu : 0x00ffd020u;
	volatile uint32_t *fb = (volatile uint32_t *)(uintptr_t)bi->fb_base;
	uint32_t x0 = bi->fb_width - 64;

	for (uint32_t y = 8; y < 32; y++) {
		for (uint32_t x = x0; x < x0 + 24; x++) {
			fb[(uint64_t)y * bi->fb_stride + x] = p;
		}
	}
#endif
}
