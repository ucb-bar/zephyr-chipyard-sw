/*
 * Qualcomm QUP GENI serial engine as a polled UART transmitter.
 *
 * UEFI leaves the debug UART's serial engine loaded with UART firmware, clocked and configured
 * (baud rate, word length, FIFO mode); Linux earlycon writes to it before any clock driver runs,
 * so it stays usable after ExitBootServices. This driver only starts one-byte TX commands:
 *
 *   wait until no M command is active   (SE_GENI_STATUS.M_GENI_CMD_ACTIVE)
 *   SE_UART_TX_TRANS_LEN = 1, SE_GENI_M_CMD0 = UART_START_TX << 27
 *   wait for M_TX_FIFO_WATERMARK, write the byte to SE_GENI_TX_FIFOn, clear the watermark
 *   wait for M_CMD_DONE, clear it
 *
 * Register offsets and bits follow the GENI programming model as used by Linux
 * (drivers/tty/serial/qcom_geni_serial.c, include/linux/soc/qcom/geni-se.h) and U-Boot
 * (drivers/serial/serial_msm_geni.c); no code is taken from either. Every wait has a timeout on
 * the arch counter; after a timeout the port is marked dead so a misconfigured engine cannot
 * stall the console. RX is not implemented (poll_in returns -1).
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#define DT_DRV_COMPAT qcom_geni_debug_uart

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/arch/cpu.h>

#define SE_GENI_STATUS           0x040
#define M_GENI_CMD_ACTIVE        BIT(0)
#define SE_UART_TX_TRANS_LEN     0x270
#define SE_GENI_M_CMD0           0x600
#define M_OPCODE_SHIFT           27
#define UART_START_TX            0x1
#define SE_GENI_M_IRQ_STATUS     0x610
#define SE_GENI_M_IRQ_EN         0x614
#define SE_GENI_M_IRQ_CLEAR      0x618
#define M_CMD_DONE_EN            BIT(0)
#define M_TX_FIFO_WATERMARK_EN   BIT(30)
#define SE_GENI_TX_FIFOn         0x700
#define SE_GENI_TX_WATERMARK_REG 0x80c
#define DEF_TX_WM                2

struct geni_cfg {
	DEVICE_MMIO_ROM;
};

struct geni_data {
	DEVICE_MMIO_RAM;
	bool dead;
	uint32_t timeouts;
};

static inline uint64_t cnt_now(void)
{
	uint64_t v;

	__asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(v));
	return v;
}

static inline uint64_t cnt_us(uint32_t us)
{
	uint64_t f;

	__asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
	return f / 1000000U * us;
}

/* wait until (reg & mask) == (set ? mask : 0); false on timeout */
static bool wait_bits(mm_reg_t base, uint32_t off, uint32_t mask, bool set, uint32_t us)
{
	const uint64_t t_end = cnt_now() + cnt_us(us);

	do {
		uint32_t v = sys_read32(base + off) & mask;

		if (set ? (v == mask) : (v == 0)) {
			return true;
		}
	} while (cnt_now() < t_end);
	return false;
}

static void geni_poll_out(const struct device *dev, unsigned char c)
{
	struct geni_data *d = dev->data;
	mm_reg_t base = DEVICE_MMIO_GET(dev);

	if (d->dead) {
		return;
	}
	if (!wait_bits(base, SE_GENI_STATUS, M_GENI_CMD_ACTIVE, false, 5000)) {
		goto timeout;
	}
	sys_write32(DEF_TX_WM, base + SE_GENI_TX_WATERMARK_REG);
	sys_write32(1, base + SE_UART_TX_TRANS_LEN);
	sys_write32(UART_START_TX << M_OPCODE_SHIFT, base + SE_GENI_M_CMD0);
	if (!wait_bits(base, SE_GENI_M_IRQ_STATUS, M_TX_FIFO_WATERMARK_EN, true, 5000)) {
		goto timeout;
	}
	sys_write32(c, base + SE_GENI_TX_FIFOn);
	sys_write32(M_TX_FIFO_WATERMARK_EN, base + SE_GENI_M_IRQ_CLEAR);
	if (!wait_bits(base, SE_GENI_M_IRQ_STATUS, M_CMD_DONE_EN, true, 5000)) {
		goto timeout;
	}
	sys_write32(M_CMD_DONE_EN, base + SE_GENI_M_IRQ_CLEAR);
	return;
timeout:
	if (++d->timeouts >= 3) {
		d->dead = true;
	}
}

static int geni_poll_in(const struct device *dev, unsigned char *c)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(c);
	return -1;
}

static int geni_init(const struct device *dev)
{
	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	mm_reg_t base = DEVICE_MMIO_GET(dev);

	/* make sure the two status bits the TX path polls are latched (the SE interrupt line is
	 * never enabled in the GIC, so this raises nothing)
	 */
	sys_write32(sys_read32(base + SE_GENI_M_IRQ_EN) | M_CMD_DONE_EN | M_TX_FIFO_WATERMARK_EN,
		    base + SE_GENI_M_IRQ_EN);
	return 0;
}

static DEVICE_API(uart, geni_api) = {
	.poll_in = geni_poll_in,
	.poll_out = geni_poll_out,
};

#define GENI_INIT(n)                                                                               \
	static const struct geni_cfg geni_cfg_##n = {DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n))};         \
	static struct geni_data geni_data_##n;                                                     \
	DEVICE_DT_INST_DEFINE(n, geni_init, NULL, &geni_data_##n, &geni_cfg_##n, PRE_KERNEL_1,     \
			      CONFIG_SERIAL_INIT_PRIORITY, &geni_api);

DT_INST_FOREACH_STATUS_OKAY(GENI_INIT)
