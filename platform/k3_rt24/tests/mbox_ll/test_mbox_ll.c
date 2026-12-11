/*
 * Host test of the K3 mailbox low-level sequences (k3_mbox_ll.h) against a
 * small behavioural model of one mailbox instance.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Model (from the register descriptions in ESOS/Linux k3_mailbox.h and the
 * datasheet's 8-word FIFO): MSG write pushes, MSG read pops (0 when empty),
 * MSG_STATUS[3:0] = count, FIFO_STATUS bit0 = full, bit1 = empty; a push
 * raises the new-message status bit in both users' IRQ_STATUS; STATUS_CLR
 * clears the written bits; EN_SET ORs the written value (it is read back as
 * the enable mask, as both vendor drivers assume); EN_CLR clears bits.
 *
 *   cc -I.. -o /tmp/t test_mbox_ll.c && /tmp/t
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t fifo[4][8], cnt[4], irq_status[2], irq_en[2], thresh[2], log_wr[64][2], nlog;

static uint32_t rd(uintptr_t base, uint32_t off)
{
	(void)base;
	if (off >= 0x40 && off < 0x50) {
		uint32_t ch = (off - 0x40) / 4, v = 0;
		if (cnt[ch]) {
			v = fifo[ch][0];
			memmove(fifo[ch], fifo[ch] + 1, (--cnt[ch]) * 4);
		}
		return v;
	}
	if (off >= 0x80 && off < 0x90) {
		uint32_t ch = (off - 0x80) / 4;
		return (cnt[ch] == 8 ? 1u : 0u) | (cnt[ch] == 0 ? 2u : 0u);
	}
	if (off >= 0xc0 && off < 0xd0) return cnt[(off - 0xc0) / 4];
	for (int u = 0; u < 2; u++) {
		if (off == 0x100 + 0x10u * u) return irq_status[u];
		if (off == 0x104 + 0x10u * u) return 0;
		if (off == 0x108 + 0x10u * u) return irq_en[u];
		if (off == 0x10c + 0x10u * u) return 0;
		if (off == 0x180 + 0x10u * u) return thresh[u];
	}
	return 0xdeadbeef;
}

static void wr(uintptr_t base, uint32_t off, uint32_t v)
{
	(void)base;
	if (nlog < 64) { log_wr[nlog][0] = off; log_wr[nlog][1] = v; nlog++; }
	if (off >= 0x40 && off < 0x50) {
		uint32_t ch = (off - 0x40) / 4;
		if (cnt[ch] < 8) fifo[ch][cnt[ch]++] = v;
		irq_status[0] |= 1u << (2 * ch);
		irq_status[1] |= 1u << (2 * ch);
		return;
	}
	for (int u = 0; u < 2; u++) {
		if (off == 0x104 + 0x10u * u) { irq_status[u] &= ~v; return; }
		if (off == 0x108 + 0x10u * u) { irq_en[u] |= v; return; }
		if (off == 0x10c + 0x10u * u) { irq_en[u] &= ~v; return; }
		if (off == 0x180 + 0x10u * u) { thresh[u] = v; return; }
	}
}

#define K3MB_RD(b, o)    rd((b), (o))
#define K3MB_WR(b, o, v) wr((b), (o), (v))
#include "../../drivers/mbox/k3_mbox_ll.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
static void reset(void) { memset(fifo, 0, sizeof fifo); memset(cnt, 0, sizeof cnt); irq_status[0] = irq_status[1] = 0; irq_en[0] = irq_en[1] = 0; nlog = 0; }

int main(void)
{
	const uintptr_t B = 0xcac91000;
	uint32_t msgs[4] = {0};

	/* RT24 (user 1) sends on ch1: arms the AP's (user 0) new-msg irq, then pushes */
	reset();
	CHECK(k3mb_send(B, 0, 1, 0x63) == 0);
	CHECK(irq_en[0] == K3MB_NEW_MSG(1));
	CHECK(irq_en[1] == 0);
	CHECK(cnt[1] == 1 && fifo[1][0] == 0x63);
	CHECK(nlog == 2 && log_wr[0][0] == 0x108 && log_wr[1][0] == 0x44);

	/* full FIFO: refuse, write nothing */
	reset();
	cnt[2] = 8;
	CHECK(k3mb_send(B, 0, 2, 1) == -1);
	CHECK(nlog == 0);

	/* rx enable: drains stale messages, arms own (user 1) new-msg irq only */
	reset();
	cnt[0] = 3;
	k3mb_rx_enable(B, 1, 0);
	CHECK(cnt[0] == 0);
	CHECK(irq_en[1] == K3MB_NEW_MSG(0) && irq_en[0] == 0);

	/* AP kicks vq1 ("kick" word, Linux spacemit_chan_send_data); RT24 services */
	reset();
	irq_en[1] = K3MB_NEW_MSG(1);
	wr(B, 0x44, 0x6b63696b);
	wr(B, 0x44, 0x6b63696b);
	nlog = 0;
	CHECK(k3mb_service(B, 1, msgs) == (1u << 1));
	CHECK(cnt[1] == 0);
	CHECK(msgs[1] == 0x6b63696b);
	CHECK((irq_status[1] & K3MB_NEW_MSG(1)) == 0);

	/* pending but not enabled (e.g. the AP's own bit): ignored */
	reset();
	irq_en[1] = K3MB_NEW_MSG(0);
	wr(B, 0x48, 7);
	CHECK(k3mb_service(B, 1, msgs) == 0);
	CHECK(cnt[2] == 1);

	/* two channels at once */
	reset();
	irq_en[1] = K3MB_NEW_MSG(0) | K3MB_NEW_MSG(1);
	wr(B, 0x40, 1);
	wr(B, 0x44, 2);
	CHECK(k3mb_service(B, 1, msgs) == 3u);
	CHECK(msgs[0] == 1 && msgs[1] == 2);

	/* rx disable writes only the channel's bit to EN_CLR */
	reset();
	irq_en[1] = 0xff;
	k3mb_rx_disable(B, 1, 3);
	CHECK(irq_en[1] == (0xffu & ~K3MB_NEW_MSG(3)));

	printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
	return fails != 0;
}
