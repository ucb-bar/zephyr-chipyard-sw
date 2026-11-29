/*
 * Console for Zephyr on the VENTUNO Q application cores: text drawn into the framebuffer UEFI
 * left scanning out (HDMI), plus a polled copy to the chosen zephyr,console UART (GENI on the
 * board, PL011 on QEMU).
 *
 * The framebuffer geometry comes from the boot-info page the EFI loader fills from the GOP
 * (struct zap_bootinfo at the zap_bootinfo node). The framebuffer is mapped write-through so
 * scrolling reads come from the cache. Row 0 is a banner, the last row a status line
 * (zap_console_status), the rows between scroll. Each CPU prints in its own colour.
 * Glyphs: Zephyr's CFB fonts (subsys/fb/cfb_fonts.c, vertically packed, LSB = top row).
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/version.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel/mm.h>
#include <zephyr/sys/printk-hooks.h>
#include <zephyr/sys/libc-hooks.h>
#include <zephyr/display/cfb.h>
#include <string.h>

#include "zap_bootinfo.h"
#include "zap_console.h"
#include "zap_log.h"

/* pull in the font tables only (the iterable font section belongs to the CFB subsystem) */
#undef FONT_ENTRY_DEFINE
#define FONT_ENTRY_DEFINE(...)
#include "cfb_fonts.c"

#if CONFIG_ZAP_CONSOLE_FONT == 0
#define FONT_W 10
#define FONT_H 16
#define FONT_TAB cfb_font_1016
#elif CONFIG_ZAP_CONSOLE_FONT == 1
#define FONT_W 15
#define FONT_H 24
#define FONT_TAB cfb_font_1524
#else
#define FONT_W 20
#define FONT_H 32
#define FONT_TAB cfb_font_2032
#endif
#define FONT_COLB (FONT_H / 8)
#define SCALE CONFIG_ZAP_CONSOLE_SCALE

#define UART_NODE DT_CHOSEN(zephyr_console)
#if DT_NODE_HAS_STATUS_OKAY(UART_NODE)
static const struct device *const con_uart = DEVICE_DT_GET(UART_NODE);
#else
static const struct device *const con_uart;
#endif

#define BI_NODE DT_NODELABEL(zap_bootinfo)

static struct {
	bool fb_ok;
	volatile uint32_t *fb;
	uint32_t w, h, stride;
	uint32_t fmt;
	uint8_t sr, sg, sb; /* bit positions for ZAP_FB_MASK */
	uint32_t cols, rows, cw, ch;
	uint32_t col, row;
	uint32_t bg;
	const struct zap_bootinfo *bi;
} con;

static struct k_spinlock con_lock;

static const uint32_t cpu_rgb[8] = {
	0xe0e0e0, /* cpu0: light grey */
	0x60ff60, /* green */
	0x60c0ff, /* light blue */
	0xffd040, /* amber */
	0xff70ff, /* magenta */
	0x40ffff, /* cyan */
	0xff8060, /* orange */
	0xc0a0ff, /* violet */
};

const struct zap_bootinfo *zap_bootinfo_get(void)
{
	return con.bi;
}

bool zap_console_fb_active(void)
{
	return con.fb_ok;
}

static uint32_t px(uint32_t rgb)
{
	uint32_t r = (rgb >> 16) & 0xff, g = (rgb >> 8) & 0xff, b = rgb & 0xff;

	switch (con.fmt) {
	case ZAP_FB_RGBX:
		return r | (g << 8) | (b << 16);
	case ZAP_FB_BGRX:
		return b | (g << 8) | (r << 16);
	default:
		return (r << con.sr) | (g << con.sg) | (b << con.sb);
	}
}

static void fill_rect(uint32_t x0, uint32_t y0, uint32_t w, uint32_t h, uint32_t p)
{
	for (uint32_t y = y0; y < y0 + h && y < con.h; y++) {
		volatile uint32_t *line = con.fb + (size_t)y * con.stride;

		for (uint32_t x = x0; x < x0 + w && x < con.w; x++) {
			line[x] = p;
		}
	}
}

static void draw_glyph(uint32_t cx, uint32_t cy, char c, uint32_t fg, uint32_t bg)
{
	const uint8_t *g = NULL;
	uint32_t x0 = cx * con.cw, y0 = cy * con.ch;

	if (c >= 32 && c <= 126) {
		g = FONT_TAB[c - 32];
	}
	for (uint32_t y = 0; y < con.ch; y++) {
		volatile uint32_t *line = con.fb + (size_t)(y0 + y) * con.stride + x0;
		uint32_t gy = y / SCALE;

		for (uint32_t x = 0; x < con.cw; x++) {
			uint32_t gx = x / SCALE;
			bool on = false;

			if (g != NULL && gx < FONT_W && gy < FONT_H) {
				on = (g[gx * FONT_COLB + gy / 8] >> (gy % 8)) & 1;
			}
			line[x] = on ? fg : bg;
		}
	}
}

static void draw_text_row(uint32_t row, const char *s, uint32_t fg, uint32_t bg)
{
	uint32_t i = 0;

	for (; s[i] && i < con.cols; i++) {
		draw_glyph(i, row, s[i], fg, bg);
	}
	if (i < con.cols) {
		fill_rect(i * con.cw, row * con.ch, (con.cols - i) * con.cw, con.ch, bg);
	}
}

/* scroll rows [1, rows-1) up by one text row and clear the new bottom row */
static void scroll(void)
{
	uint32_t y_top = con.ch, y_end = (con.rows - 1) * con.ch;
	size_t bytes = (size_t)con.cols * con.cw * 4;

	for (uint32_t y = y_top; y + con.ch < y_end; y++) {
		memcpy((void *)(con.fb + (size_t)y * con.stride),
		       (const void *)(con.fb + (size_t)(y + con.ch) * con.stride), bytes);
	}
	fill_rect(0, y_end - con.ch, con.cols * con.cw, con.ch, con.bg);
}

static void fb_newline(void)
{
	con.col = 0;
	if (con.row + 1 < con.rows - 1) {
		con.row++;
	} else {
		scroll();
	}
}

static void fb_putc(int c)
{
	uint32_t cpu = arch_curr_cpu()->id & 7;

	switch (c) {
	case '\n':
		fb_newline();
		return;
	case '\r':
		con.col = 0;
		return;
	case '\t':
		do {
			fb_putc(' ');
		} while (con.col % 8);
		return;
	default:
		break;
	}
	if (con.col >= con.cols) {
		fb_newline();
	}
	draw_glyph(con.col, con.row, (char)c, px(cpu_rgb[cpu]), con.bg);
	con.col++;
}

static int zap_out(int c)
{
	k_spinlock_key_t key = k_spin_lock(&con_lock);

	if (con.fb_ok) {
		fb_putc(c);
	}
	if (con_uart != NULL && device_is_ready(con_uart)) {
		if (c == '\n') {
			uart_poll_out(con_uart, '\r');
		}
		uart_poll_out(con_uart, (unsigned char)c);
	}
	k_spin_unlock(&con_lock, key);
	return c;
}

void zap_console_status(const char *s)
{
	if (!con.fb_ok) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&con_lock);

	draw_text_row(con.rows - 1, s, px(0xffff60), px(0x202880));
	k_spin_unlock(&con_lock, key);
}

static uint8_t mask_shift(uint32_t m)
{
	uint8_t s = 0;

	if (m == 0) {
		return 0;
	}
	while (!(m & 1)) {
		m >>= 1;
		s++;
	}
	/* top 8 bits of a wider field */
	while (m > 0xff) {
		m >>= 1;
		s++;
	}
	return s;
}

static void fb_setup(const struct zap_bootinfo *bi)
{
	uint8_t *va;
	size_t size = (size_t)bi->fb_stride * bi->fb_height * 4;

	if (!(bi->flags & ZAP_BI_FB_VALID) || size > CONFIG_ZAP_CONSOLE_FB_MAX) {
		return;
	}
	size = ROUND_UP(size + (bi->fb_base & (CONFIG_MMU_PAGE_SIZE - 1)), CONFIG_MMU_PAGE_SIZE);
	k_mem_map_phys_bare(&va, ROUND_DOWN(bi->fb_base, CONFIG_MMU_PAGE_SIZE), size,
			    K_MEM_PERM_RW | K_MEM_CACHE_WT);
	if (va == NULL) {
		return;
	}
	con.fb = (volatile uint32_t *)(va + (bi->fb_base & (CONFIG_MMU_PAGE_SIZE - 1)));
	con.w = bi->fb_width;
	con.h = bi->fb_height;
	con.stride = bi->fb_stride;
	con.fmt = bi->fb_format;
	con.sr = mask_shift(bi->fb_mask_r);
	con.sg = mask_shift(bi->fb_mask_g);
	con.sb = mask_shift(bi->fb_mask_b);
	con.cw = FONT_W * SCALE;
	con.ch = FONT_H * SCALE;
	con.cols = con.w / con.cw;
	con.rows = con.h / con.ch;
	if (con.cols < 20 || con.rows < 4) {
		return;
	}
	con.bg = px(0x000010);
	fill_rect(0, 0, con.w, con.h, con.bg);
	con.row = 1;
	con.col = 0;
	con.fb_ok = true;
}

static int zap_console_init(void)
{
#if DT_NODE_HAS_STATUS_OKAY(BI_NODE)
	const struct zap_bootinfo *bi = (const struct zap_bootinfo *)DT_REG_ADDR(BI_NODE);

	if (bi->magic == ZAP_BOOTINFO_MAGIC && bi->version == ZAP_BOOTINFO_VERSION) {
		con.bi = bi;
		fb_setup(bi);
	}
#endif
	__printk_hook_install(zap_out);
	__stdout_hook_install(zap_out);
	zap_log(ZAP_RL_Z_CONSOLE, con.fb_ok ? 1 : 0);
	if (con.fb_ok) {
		char b[160];

		snprintk(b, sizeof(b), " Zephyr %s on VENTUNO Q (QCS8275 app cores) | EL%u | %ux%u fb %s",
			 KERNEL_VERSION_STRING, (unsigned int)con.bi->current_el, con.w, con.h,
			 con.fmt == ZAP_FB_BGRX ? "BGRX" : con.fmt == ZAP_FB_RGBX ? "RGBX" : "mask");
		draw_text_row(0, b, px(0x000000), px(0x60d060));
		draw_text_row(con.rows - 1, " status: booting", px(0xffff60), px(0x202880));
	}
	return 0;
}

/* report the loader's view once the timer and printk work */
static int zap_console_report(void)
{
	const struct zap_bootinfo *bi = con.bi;

	if (bi == NULL) {
		printk("[zap] no boot info (not started by the EFI loader)\n");
		return 0;
	}
	uint64_t f = bi->cntfrq ? bi->cntfrq : 1;

	printk("[zap] loader: %s boot, EL%u, MPIDR 0x%llx, fw \"%s\" rev 0x%x\n",
	       (bi->flags & ZAP_BI_RAW_BOOT) ? "raw" : "UEFI", (unsigned int)bi->current_el,
	       (unsigned long long)bi->mpidr, bi->fw_vendor, bi->fw_revision);
	printk("[zap] region 0x%llx +%llu MiB, payload %llu B, CNTFRQ %llu Hz\n",
	       (unsigned long long)bi->region_base, (unsigned long long)(bi->region_size >> 20),
	       (unsigned long long)bi->payload_size, (unsigned long long)bi->cntfrq);
	if (bi->flags & ZAP_BI_EFI_BOOT) {
		printk("[zap] loader entry -> ExitBootServices %llu us, -> jump %llu us; %u map "
		       "entries, %llu MiB conventional\n",
		       (unsigned long long)((bi->cnt_ebs - bi->cnt_entry) * 1000000ULL / f),
		       (unsigned long long)((bi->cnt_jump - bi->cnt_ebs) * 1000000ULL / f),
		       bi->mmap_entries, (unsigned long long)(bi->ram_conventional_pages >> 8));
	}
	printk("[zap] jump -> this line %llu us\n",
	       (unsigned long long)((k_cycle_get_64() - bi->cnt_jump) * 1000000ULL / f));
	if (bi->flags & ZAP_BI_FB_VALID) {
		printk("[zap] fb 0x%llx %ux%u stride %u fmt %u (%s)\n", (unsigned long long)bi->fb_base,
		       bi->fb_width, bi->fb_height, bi->fb_stride, bi->fb_format,
		       con.fb_ok ? "console on" : "not mapped");
	} else {
		printk("[zap] no usable GOP framebuffer\n");
	}
	return 0;
}

/* before the GIC (CONFIG_INTC_INIT_PRIORITY): a fault in interrupt-controller set-up under the
 * hypervisor still reaches the screen
 */
SYS_INIT(zap_console_init, PRE_KERNEL_1, 1);
SYS_INIT(zap_console_report, POST_KERNEL, 99);
