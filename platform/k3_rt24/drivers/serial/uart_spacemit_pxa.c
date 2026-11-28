/*
 * SpacemiT PXA-style UART, polling only.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Register layout: 16550 with 32-bit stride (ESOS
 * platform/rt24/os1_rcpu/_register_defination.h pxa_uart_reg_t). The unit is
 * enabled by IER.UUE (bit 6, ESOS drivers/uart/pxa_uart.h). Baud rate and pin
 * mux are left as the boot firmware set them; ESOS programs the UART clock
 * through its CCU driver (clk_set_rate(baud * 16), pxa_uart.c:53-85), which
 * has no Zephyr counterpart here.
 */
#define DT_DRV_COMPAT spacemit_pxa_uart

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/arch/cpu.h>

#define PXA_RBR 0x00
#define PXA_THR 0x00
#define PXA_IER 0x04
#define PXA_LSR 0x14

#define PXA_IER_UUE   BIT(6)
#define PXA_LSR_DR    BIT(0)
#define PXA_LSR_THRE  BIT(5)
#define PXA_TX_SPIN   1000000u

struct pxa_uart_config {
	mem_addr_t base;
};

static int pxa_poll_in(const struct device *dev, unsigned char *c)
{
	const struct pxa_uart_config *cfg = dev->config;

	if (!(sys_read32(cfg->base + PXA_LSR) & PXA_LSR_DR)) {
		return -1;
	}
	*c = (unsigned char)sys_read32(cfg->base + PXA_RBR);
	return 0;
}

static void pxa_poll_out(const struct device *dev, unsigned char c)
{
	const struct pxa_uart_config *cfg = dev->config;
	uint32_t spin = PXA_TX_SPIN;

	/* bounded wait, as ESOS pxa_uart_putchar: never hang the core on a
	 * UART that is clock-gated or owned by someone else */
	while (!(sys_read32(cfg->base + PXA_LSR) & PXA_LSR_THRE) && --spin) {
	}
	if (spin) {
		sys_write32(c, cfg->base + PXA_THR);
	}
}

static DEVICE_API(uart, pxa_uart_api) = {
	.poll_in = pxa_poll_in,
	.poll_out = pxa_poll_out,
};

static int pxa_uart_init(const struct device *dev)
{
	const struct pxa_uart_config *cfg = dev->config;

	sys_write32(sys_read32(cfg->base + PXA_IER) | PXA_IER_UUE, cfg->base + PXA_IER);
	return 0;
}

#define PXA_UART_INIT(n)                                                                           \
	static const struct pxa_uart_config pxa_uart_cfg_##n = {.base = DT_INST_REG_ADDR(n)};      \
	DEVICE_DT_INST_DEFINE(n, pxa_uart_init, NULL, NULL, &pxa_uart_cfg_##n, PRE_KERNEL_1,       \
			      CONFIG_SERIAL_INIT_PRIORITY, &pxa_uart_api);

DT_INST_FOREACH_STATUS_OKAY(PXA_UART_INIT)
