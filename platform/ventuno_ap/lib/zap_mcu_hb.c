/*
 * MCU board-watchdog heartbeat and stage codes from the application cores (tracker C504).
 *
 * The VENTUNO Q's STM32H5 watches SoC GPIO_42 (TLMM pin 42 -> MCU PG11). While it is armed,
 * a missing edge for its timeout power-cycles the board. Linux arms it and toggles the line
 * from vq-mcu-heartbeat.service. Before rebooting into a Zephyr one-shot,
 * `vq_wdog_ctl oneshot` keeps it armed with a longer timeout. This file takes over the
 * heartbeat once the kernel runs, so a one-shot that hangs (no timer interrupts) is
 * power-cycled back to Linux.
 *
 * Signals on the line:
 * - Heartbeat: one edge every CONFIG_ZAP_MCU_HB_PERIOD_MS, from a 10 ms k_timer (ISR context,
 *   so busy test threads on every CPU cannot starve it).
 * - Stage code N: N pulses of 10 ms high / 10 ms low, then >= 400 ms of quiet. The MCU
 *   appends each stage to its flash log (`vq_wdog_ctl log`), so the last stage of a hung
 *   run survives the power cycle:
 *     2 kernel up, 3 main() entered, 4 result PASS, 5 result FAIL, 6 fatal error,
 *     7 zap watchdog expired, 8 reset requested (sent synchronously just before PSCI reset).
 *
 * TLMM register layout (Linux drivers/pinctrl/qcom/pinctrl-qcs8300.c):
 *   CFG at base + 0x1000 * pin: FUNC[5:2] = 0 (GPIO), DRV[8:6], OE bit 9, PULL[1:0];
 *   IN_OUT at CFG + 4, OUT = bit 1.
 * Runs only on the board: CNTFRQ must be 19.2 MHz and the CPU a Cortex-A78C or A55. QEMU virt
 * (cortex-a76, 62.5 MHz) has no TLMM there, so it is skipped.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/printk.h>
#include "zap_mcu_hb.h"

#define TLMM_BASE 0x0f100000UL
#define HB_PIN 42
#define CFG_OFF 0x0
#define IO_OFF 0x4
#define TICK_MS 10
#define QUIET_TICKS 40 /* >= 400 ms after a stage burst */

static mm_reg_t gpio_regs;
static int level;
static uint32_t ticks;
static atomic_t pending; /* stage code waiting to be sent */
static int burst_left;   /* edges left in the current burst */
static int quiet;        /* ticks of silence after a burst */
static bool active;

static inline void set_line(int v)
{
	level = v;
	sys_write32(v ? BIT(1) : 0, gpio_regs + IO_OFF);
}

static void hb_tick(struct k_timer *t)
{
	if (burst_left > 0) {
		set_line(!level);
		if (--burst_left == 0) {
			quiet = QUIET_TICKS;
		}
		return;
	}
	if (quiet > 0) {
		quiet--;
		return;
	}
	int n = (int)atomic_set(&pending, 0);

	if (n >= 2) {
		/* start from low so the burst is exactly n high pulses */
		if (level) {
			set_line(0);
		}
		burst_left = 2 * n;
		return;
	}
	if (++ticks >= CONFIG_ZAP_MCU_HB_PERIOD_MS / TICK_MS) {
		ticks = 0;
		set_line(!level);
	}
}
K_TIMER_DEFINE(hb_timer, hb_tick, NULL);

void zap_mcu_stage(int n)
{
	if (active && n >= 2 && n <= 15) {
		atomic_set(&pending, n);
	}
}

/* For paths that are about to reset (or run with interrupts off): bit-bang the burst now. */
void zap_mcu_stage_sync(int n)
{
	if (!active || n < 2 || n > 15) {
		return;
	}
	k_timer_stop(&hb_timer);
	set_line(0);
	k_busy_wait(20000);
	for (int i = 0; i < n; i++) {
		set_line(1);
		k_busy_wait(10000);
		set_line(0);
		k_busy_wait(10000);
	}
	k_busy_wait(450000); /* let the MCU close the burst (300 ms quiet) and log it */
}

void zap_mcu_on_log(uint16_t stage, uint64_t arg)
{
	switch (stage) {
	case 0x15: /* ZAP_RL_Z_MAIN */
		zap_mcu_stage(3);
		break;
	case 0x21: /* ZAP_RL_RESULT */
		zap_mcu_stage((arg & 1) ? 4 : 5);
		break;
	case 0xb0: /* ZAP_RL_Z_FATAL: the fatal handler may run with interrupts off */
		zap_mcu_stage_sync(6);
		break;
	case 0xb2: /* ZAP_RL_Z_WATCHDOG */
		zap_mcu_stage_sync(7);
		break;
	case 0x40: /* ZAP_RL_RESET_REQ */
		zap_mcu_stage_sync(8);
		break;
	default:
		break;
	}
}

static bool on_board(void)
{
	uint64_t frq, midr;

	__asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frq));
	__asm__ volatile("mrs %0, midr_el1" : "=r"(midr));
	uint32_t impl = (midr >> 24) & 0xff, part = (midr >> 4) & 0xfff;

	return frq == 19200000 && impl == 0x41 && (part == 0xd4b || part == 0xd05);
}

static int zap_mcu_hb_init(void)
{
	if (!on_board()) {
		printk("[zap] MCU heartbeat: off (not the VENTUNO Q)\n");
		return 0;
	}
	device_map(&gpio_regs, TLMM_BASE + 0x1000UL * HB_PIN, 0x1000, K_MEM_CACHE_NONE);
	set_line(0);
	sys_write32(BIT(9), gpio_regs + CFG_OFF); /* GPIO function, output, 2 mA, no pull */
	active = true;
	k_timer_start(&hb_timer, K_MSEC(TICK_MS), K_MSEC(TICK_MS));
	zap_mcu_stage(2);
	printk("[zap] MCU heartbeat on GPIO_%d every %d ms (stage 2 sent)\n", HB_PIN,
	       CONFIG_ZAP_MCU_HB_PERIOD_MS);
	return 0;
}
SYS_INIT(zap_mcu_hb_init, POST_KERNEL, 97);
