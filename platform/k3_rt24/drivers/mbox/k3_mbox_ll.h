/*
 * SpacemiT K3 mailbox: register map and low-level operations.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Reimplemented from the documented register layout (struct mbox_reg_desc in
 * ESOS bsp/spacemit/drivers/mailbox/k3_mailbox.h and Linux
 * drivers/mailbox/spacemit/k3_mailbox.h) and the access sequences of both
 * drivers; no vendor code is copied. Each instance has 4 channels with an
 * 8 x 32-bit FIFO (K3 datasheet 2.9.7) and two "users", each with its own
 * interrupt status/enable block and threshold register:
 *
 *   0x040 + 4*ch  MSG          write pushes, read pops
 *   0x080 + 4*ch  FIFO_STATUS  bit0 full, bit1 empty
 *   0x0c0 + 4*ch  MSG_STATUS   bits[3:0] messages in FIFO
 *   0x100 + 16*u  IRQ_STATUS / +4 STATUS_CLR / +8 EN_SET / +0xc EN_CLR
 *   0x180 + 16*u  THRESH       4-bit new-msg / not-full thresholds per channel
 *   bit 2*ch = new message, bit 2*ch+1 = FIFO not full
 *
 * The application processor is user 0 and the RT24 user 1 (neither side sets
 * "ap-communicate"/"rcpu-communicate" on the Pico-ITX). A sender enables the
 * *receiver's* new-message interrupt before writing (ESOS
 * spacemit_chan_send_data, Linux spacemit_chan_send_data); the receiver
 * drains the FIFO and clears its status bit. Messages are doorbells: Linux
 * writes "kick", ESOS 'c'; the content is ignored on both sides.
 *
 * K3MB_RD/K3MB_WR are the only accessors so the logic can be tested on a host
 * against a register model (platform/k3_rt24/tests/mbox_ll).
 */
#ifndef K3_MBOX_LL_H_
#define K3_MBOX_LL_H_

#include <stdint.h>

#define K3MB_NUM_CHANNELS 4
#define K3MB_FIFO_DEPTH   8

#define K3MB_MSG(ch)         (0x040u + 4u * (ch))
#define K3MB_FIFO_STATUS(ch) (0x080u + 4u * (ch))
#define K3MB_MSG_STATUS(ch)  (0x0c0u + 4u * (ch))
#define K3MB_IRQ_STATUS(u)   (0x100u + 0x10u * (u))
#define K3MB_IRQ_STAT_CLR(u) (0x104u + 0x10u * (u))
#define K3MB_IRQ_EN_SET(u)   (0x108u + 0x10u * (u))
#define K3MB_IRQ_EN_CLR(u)   (0x10cu + 0x10u * (u))
#define K3MB_THRESH(u)       (0x180u + 0x10u * (u))

#define K3MB_FIFO_FULL       (1u << 0)
#define K3MB_NUM_MSG_MASK    0xfu
#define K3MB_NEW_MSG(ch)     (1u << (2u * (ch)))
#define K3MB_NOT_FULL(ch)    (1u << (2u * (ch) + 1u))

#ifndef K3MB_RD
#include <zephyr/arch/cpu.h>
#define K3MB_RD(base, off)      sys_read32((mem_addr_t)(base) + (off))
#define K3MB_WR(base, off, val) sys_write32((val), (mem_addr_t)(base) + (off))
#endif

/* Drop everything queued on a channel; returns the last word read. */
static inline uint32_t k3mb_drain(uintptr_t base, uint32_t ch)
{
	uint32_t msg, n, guard = K3MB_FIFO_DEPTH + 1u;

	do {
		msg = K3MB_RD(base, K3MB_MSG(ch));
		n = K3MB_RD(base, K3MB_MSG_STATUS(ch)) & K3MB_NUM_MSG_MASK;
	} while (n != 0u && --guard != 0u);

	return msg;
}

/* Read-modify-write OR, the access pattern both vendor drivers use for the
 * EN_SET and STATUS_CLR registers. */
static inline void k3mb_or(uintptr_t base, uint32_t off, uint32_t bits)
{
	K3MB_WR(base, off, K3MB_RD(base, off) | bits);
}

/* Returns 0, or -1 if the FIFO is full. */
static inline int k3mb_send(uintptr_t base, uint32_t remote_user, uint32_t ch, uint32_t word)
{
	if (K3MB_RD(base, K3MB_FIFO_STATUS(ch)) & K3MB_FIFO_FULL) {
		return -1;
	}
	k3mb_or(base, K3MB_IRQ_EN_SET(remote_user), K3MB_NEW_MSG(ch));
	K3MB_WR(base, K3MB_MSG(ch), word);
	return 0;
}

static inline void k3mb_rx_enable(uintptr_t base, uint32_t local_user, uint32_t ch)
{
	(void)k3mb_drain(base, ch);
	k3mb_or(base, K3MB_IRQ_EN_SET(local_user), K3MB_NEW_MSG(ch));
}

/* Single-bit write; whether EN_CLR is write-1-to-clear is not documented
 * (both vendor drivers read-OR-write it). Only used on shutdown. */
static inline void k3mb_rx_disable(uintptr_t base, uint32_t local_user, uint32_t ch)
{
	K3MB_WR(base, K3MB_IRQ_EN_CLR(local_user), K3MB_NEW_MSG(ch));
}

/*
 * Interrupt service: for every channel with a pending, enabled new-message
 * bit, drain the FIFO, clear the bit and report it in the returned mask;
 * last words go to msgs[ch].
 */
static inline uint32_t k3mb_service(uintptr_t base, uint32_t local_user,
				    uint32_t msgs[K3MB_NUM_CHANNELS])
{
	uint32_t status = K3MB_RD(base, K3MB_IRQ_STATUS(local_user)) &
			  K3MB_RD(base, K3MB_IRQ_EN_SET(local_user));
	uint32_t hit = 0u;

	for (uint32_t ch = 0u; ch < K3MB_NUM_CHANNELS; ch++) {
		if (status & K3MB_NEW_MSG(ch)) {
			msgs[ch] = k3mb_drain(base, ch);
			k3mb_or(base, K3MB_IRQ_STAT_CLR(local_user), K3MB_NEW_MSG(ch));
			hit |= 1u << ch;
		}
	}
	return hit;
}

#endif /* K3_MBOX_LL_H_ */
