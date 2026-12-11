/*
 * RT24 #1 board probe, loaded by the SPL from esos.itb in place of ESOS os1.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Combines the hello_world checks (hart id, ISA, timer against the cycle
 * counter), the rpmsg echo service ("rpmsg-raw", so Linux rpmsg_char makes
 * /dev/rpmsgN) and the xs_periodic loop, because the only channel Linux can
 * observe on this board is rpmsg (RUART0 is not wired, the log ring is in a
 * no-map carve-out). Messages starting with '!' are commands, anything else is
 * echoed unchanged:
 *   !info          text: hart, ISA, timer check, counters
 *   !log           tail of the shared-memory printk ring
 *   !t             "!t" + 8-byte little-endian RT24 mtime at receipt
 *   !xs P N        run N releases of period P us (xs_os.h), reply with stats
 *   !rtt N         RT24-initiated round trips: send N "~<seq>" messages, each
 *                  echoed by the Linux side; reply with mtime-tick stats
 */
#include <zephyr/kernel.h>
#include <zephyr/arch/riscv/csr.h>
#include <zephyr/devicetree.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <rt24_rpmsg.h>
#include <rt24_shmem_log.h>
#include <xs_os.h>

#define SERVICE "rpmsg-raw"
#define LOGHDR ((volatile struct rt24_log_hdr *)DT_REG_ADDR(DT_CHOSEN(spacemit_rt24_log)))

static struct rpmsg_endpoint ept;
static atomic_t n_echo, n_cmd;
static uint64_t misa, hartid, boot_mtime, boot_mcycle;
static uint64_t chk_ticks, chk_cycles; /* k_msleep(100) */
static int timer_ok;
static char reply[480];

static K_SEM_DEFINE(xs_sem, 0, 1);
static K_SEM_DEFINE(pong_sem, 0, 1);
static volatile int job; /* 1 = xs, 2 = rtt */
static unsigned int rtt_n;
static uint32_t xs_src;
static unsigned int xs_period_us, xs_iters;

static void isa_str(char *s)
{
	int n = 0;

	for (int i = 0; i < 26; i++) {
		if (misa & (1ull << i)) {
			s[n++] = 'a' + i;
		}
	}
	s[n] = 0;
}

static int send_str(uint32_t dst, int len)
{
	return rpmsg_sendto(&ept, reply, len, dst);
}

static int cb(struct rpmsg_endpoint *e, void *data, size_t len, uint32_t src, void *priv)
{
	const char *m = data;

	ARG_UNUSED(priv);
	if (len > 0 && m[0] == '~') {
		k_sem_give(&pong_sem);
		return RPMSG_SUCCESS;
	}
	if (len == 0 || m[0] != '!') {
		atomic_inc(&n_echo);
		return rpmsg_sendto(e, data, len, src) < 0 ? RPMSG_ERR_NO_BUFF : RPMSG_SUCCESS;
	}
	atomic_inc(&n_cmd);
	if (len >= 2 && m[1] == 't') {
		uint64_t now = k_cycle_get_64();

		reply[0] = '!';
		reply[1] = 't';
		memcpy(&reply[2], &now, 8);
		send_str(src, 10);
	} else if (len >= 5 && !strncmp(m, "!info", 5)) {
		char isa[27];

		isa_str(isa);
		int n = snprintf(reply, sizeof(reply),
			"rt24_probe board=%s mhartid=%llu misa=0x%llx rv64%s mtime_hz=%u "
			"timer_ok=%d k_msleep(100): %llu ticks %llu mcycle (core %llu kHz) "
			"boot mtime=%llu mcycle=%llu now mtime=%llu uptime_ms=%lld echoed=%ld cmds=%ld",
			CONFIG_BOARD_TARGET, (unsigned long long)hartid, (unsigned long long)misa,
			isa, CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC, timer_ok,
			(unsigned long long)chk_ticks, (unsigned long long)chk_cycles,
			chk_ticks ? (unsigned long long)(chk_cycles * (CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC / 1000) / chk_ticks) : 0ull,
			(unsigned long long)boot_mtime, (unsigned long long)boot_mcycle,
			(unsigned long long)k_cycle_get_64(), (long long)k_uptime_get(),
			(long)atomic_get(&n_echo), (long)atomic_get(&n_cmd));
		send_str(src, MIN(n, (int)sizeof(reply) - 1));
	} else if (len >= 4 && !strncmp(m, "!log", 4)) {
		volatile struct rt24_log_hdr *h = LOGHDR;
		uint32_t wr = h->wr, sz = h->size, n = MIN(wr, (uint32_t)sizeof(reply));

		n = MIN(n, sz);
		for (uint32_t i = 0; i < n; i++) {
			reply[i] = h->buf[(wr - n + i) % sz];
		}
		send_str(src, n);
	} else if (len >= 3 && !strncmp(m, "!xs", 3)) {
		char tmp[32] = {0};

		memcpy(tmp, m, MIN(len, sizeof(tmp) - 1));
		char *p = tmp + 3;

		xs_period_us = strtoul(p, &p, 10);
		xs_iters = strtoul(p, &p, 10);
		if (xs_period_us == 0) {
			xs_period_us = 1000;
		}
		if (xs_iters == 0 || xs_iters > 1000000) {
			xs_iters = 2000;
		}
		xs_src = src;
		job = 1;
		k_sem_give(&xs_sem);
	} else if (len >= 4 && !strncmp(m, "!rtt", 4)) {
		char tmp[24] = {0};

		memcpy(tmp, m, MIN(len, sizeof(tmp) - 1));
		rtt_n = strtoul(tmp + 4, NULL, 10);
		if (rtt_n == 0 || rtt_n > 100000) {
			rtt_n = 1000;
		}
		xs_src = src;
		job = 2;
		k_sem_give(&xs_sem);
	} else {
		send_str(src, snprintf(reply, sizeof(reply), "unknown command"));
	}
	return RPMSG_SUCCESS;
}

/* xs_periodic body (samples/k3_rt24/xs_periodic) with a lateness histogram */
static void run_xs(void)
{
	static const uint32_t edges_ns[] = {500, 1000, 2000, 5000, 10000, 20000, 50000, 100000};
	uint32_t hist[ARRAY_SIZE(edges_ns) + 1] = {0};
	const uint64_t period = (uint64_t)xs_period_us * XPURT_TICKS_PER_SEC / 1000000u;
	const uint64_t spin = 50ull * XPURT_TICKS_PER_SEC / 1000000u;
	uint64_t lmin = UINT64_MAX, lmax = 0, lsum = 0, bmin = UINT64_MAX, bmax = 0;
	int32_t x = 1 << 16, v = 0;
	int prio = k_thread_priority_get(k_current_get());
	uint64_t next;

	xs_os_set_rt_prio(1);
	next = k_cycle_get_64() + period;
	for (unsigned int i = 0; i < xs_iters; i++) {
		xs_os_sleep_until(next - spin);
		while (k_cycle_get_64() < next) {
		}
		uint64_t t0 = k_cycle_get_64();
		int32_t u = -(x * 4 + v * 2);

		v += u >> 6;
		x += v >> 6;
		uint64_t t1 = k_cycle_get_64();
		uint64_t l = t0 - next, lns = l * 1000000000ull / XPURT_TICKS_PER_SEC;
		int b = 0;

		while (b < (int)ARRAY_SIZE(edges_ns) && lns >= edges_ns[b]) {
			b++;
		}
		hist[b]++;
		lmin = MIN(lmin, l);
		lmax = MAX(lmax, l);
		lsum += l;
		bmin = MIN(bmin, t1 - t0);
		bmax = MAX(bmax, t1 - t0);
		next += period;
	}
	k_thread_priority_set(k_current_get(), prio);

	int n = snprintf(reply, sizeof(reply),
		"xs os=%s period_us=%u iters=%u ticks_per_s=%llu lateness_ticks min %llu mean %llu "
		"max %llu (max %llu ns) body_ticks min %llu max %llu x=%d hist_ns<500,1k,2k,5k,10k,20k,50k,100k,inf:",
		XS_OS_NAME, xs_period_us, xs_iters, (unsigned long long)XPURT_TICKS_PER_SEC,
		(unsigned long long)lmin, (unsigned long long)(lsum / xs_iters),
		(unsigned long long)lmax,
		(unsigned long long)(lmax * 1000000000ull / XPURT_TICKS_PER_SEC),
		(unsigned long long)bmin, (unsigned long long)bmax, x);
	for (int i = 0; i < (int)ARRAY_SIZE(hist) && n < (int)sizeof(reply) - 12; i++) {
		n += snprintf(reply + n, sizeof(reply) - n, " %u", hist[i]);
	}
	printk("%s\n", reply);
	send_str(xs_src, n);
}

static int cmp_u32(const void *a, const void *b)
{
	uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;

	return x < y ? -1 : x > y;
}

static uint32_t rtt_buf[100000];

/* RT24 -> Linux -> RT24 round trips, timed on mtime */
static void run_rtt(void)
{
	char msg[16];
	unsigned int ok = 0;

	for (unsigned int i = 0; i < rtt_n; i++) {
		int l = snprintf(msg, sizeof(msg), "~%u", i);
		uint64_t t0 = k_cycle_get_64();

		rpmsg_sendto(&ept, msg, l, xs_src);
		if (k_sem_take(&pong_sem, K_MSEC(100)) == 0) {
			rtt_buf[ok++] = (uint32_t)(k_cycle_get_64() - t0);
		}
	}
	qsort(rtt_buf, ok, sizeof(rtt_buf[0]), cmp_u32);
	int n = snprintf(reply, sizeof(reply), "rtt_rt24 n=%u ok=%u ticks(24MHz) min %u p50 %u p90 %u p99 %u p999 %u max %u",
			 rtt_n, ok, ok ? rtt_buf[0] : 0, ok ? rtt_buf[ok / 2] : 0,
			 ok ? rtt_buf[ok * 9 / 10] : 0, ok ? rtt_buf[ok * 99 / 100] : 0,
			 ok ? rtt_buf[(unsigned int)((uint64_t)ok * 999 / 1000)] : 0, ok ? rtt_buf[ok - 1] : 0);
	printk("%s\n", reply);
	send_str(xs_src, n);
}

int main(void)
{
	struct rpmsg_device *rdev;
	char isa[27];

	boot_mtime = k_cycle_get_64();
	boot_mcycle = csr_read(mcycle);
	misa = csr_read(misa);
	hartid = csr_read(mhartid);
	isa_str(isa);
	printk("rt24_probe: %s mhartid=%llu misa=0x%llx rv64%s\n", CONFIG_BOARD_TARGET,
	       (unsigned long long)hartid, (unsigned long long)misa, isa);

	/* does mtime advance? ~2 ms of core cycles at 614.4 MHz */
	uint64_t m0 = k_cycle_get_64(), c0 = csr_read(mcycle);

	while (csr_read(mcycle) - c0 < 1228800u) {
	}
	timer_ok = k_cycle_get_64() != m0;
	rt24_rpmsg_timer_ok = timer_ok;
	if (timer_ok) {
		uint64_t t0 = k_cycle_get_64(), r0 = csr_read(mcycle);

		k_msleep(100);
		chk_ticks = k_cycle_get_64() - t0;
		chk_cycles = csr_read(mcycle) - r0;
	}
	printk("rt24_probe: timer_ok=%d k_msleep(100) %llu ticks %llu mcycle\n", timer_ok,
	       (unsigned long long)chk_ticks, (unsigned long long)chk_cycles);

	rdev = rt24_rpmsg_init(NULL);
	if (rdev == NULL) {
		printk("rt24_probe: rpmsg init failed\n");
		return 0;
	}
	int ret = rpmsg_create_ept(&ept, rdev, SERVICE, RPMSG_ADDR_ANY, RPMSG_ADDR_ANY, cb, NULL);

	printk("rt24_probe: endpoint '%s' addr 0x%x (%d)\n", SERVICE, ept.addr, ret);
	for (;;) {
		k_sem_take(&xs_sem, K_FOREVER);
		if (job == 2) {
			run_rtt();
		} else {
			run_xs();
		}
	}
	return 0;
}
