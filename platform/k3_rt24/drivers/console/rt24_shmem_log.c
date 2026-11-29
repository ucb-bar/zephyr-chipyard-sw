/*
 * printk/stdout tee: a ring in the spacemit,rt24-log region plus, when ready,
 * polled output on the chosen zephyr,console UART.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/init.h>
#include <zephyr/sys/printk-hooks.h>
#include <zephyr/sys/libc-hooks.h>
#include <rt24_shmem_log.h>
#include <zephyr/cache.h>

#define LOG_NODE DT_CHOSEN(spacemit_rt24_log)
#define LOG_BASE DT_REG_ADDR(LOG_NODE)
#define LOG_SIZE DT_REG_SIZE(LOG_NODE)

static volatile struct rt24_log_hdr *const hdr = (volatile struct rt24_log_hdr *)LOG_BASE;

#if DT_HAS_CHOSEN(zephyr_console)
static const struct device *const uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
#else
static const struct device *const uart;
#endif
static bool uart_ok;

static int rt24_log_out(int c)
{
	uint32_t wr = hdr->wr;

	hdr->buf[wr % hdr->size] = (char)c;
	hdr->wr = wr + 1;
	if (c == '\n') {
		sys_cache_data_flush_all(); /* the AP reads this ring from DDR */
	}
	if (uart_ok) {
		if (c == '\n') {
			uart_poll_out(uart, '\r');
		}
		uart_poll_out(uart, (unsigned char)c);
	}
	return c;
}

static int rt24_log_init(void)
{
	uint32_t boots = (hdr->magic == RT24_LOG_MAGIC) ? hdr->boots + 1 : 1;

	hdr->size = LOG_SIZE - sizeof(struct rt24_log_hdr);
	hdr->wr = 0;
	hdr->boots = boots;
	hdr->magic = RT24_LOG_MAGIC;
	sys_cache_data_flush_all();
	__printk_hook_install(rt24_log_out);
	__stdout_hook_install(rt24_log_out);
	return 0;
}

/* the UART is initialised later in PRE_KERNEL_1; start teeing to it after */
static int rt24_log_uart_init(void)
{
	uart_ok = (uart != NULL) && device_is_ready(uart);
	return 0;
}

SYS_INIT(rt24_log_init, PRE_KERNEL_1, CONFIG_CONSOLE_INIT_PRIORITY);
SYS_INIT(rt24_log_uart_init, PRE_KERNEL_2, 0);
