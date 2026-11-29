/*
 * RAM log shared by the EFI loader, Zephyr and the Linux reader (scripts/zap_ramlog_read.py).
 * It sits in a fixed physical region (devicetree node "zap,ram-log") that survives a warm reset
 * and that Linux reads back after the next boot.
 *
 * Layout: a 64-byte header, then a ring of 32-byte records. Every write is cleaned to the point
 * of coherency (DC CIVAC + DSB SY), so records reach DRAM even if the CPU hangs or resets right
 * after. Records carry their own magic, boot number, sequence number and an 8-bit checksum
 * (all 32 bytes sum to 0 mod 256); the reader ignores anything that does not validate.
 * The loader increments `boot` once per run; records of earlier runs stay until the ring wraps.
 *
 * Plain C, no Zephyr or UEFI headers. Writers: zap_rl_put() single-threaded (loader; Zephyr
 * before the MMU is on), zap_rl_put_mt() with an atomic sequence counter (Zephyr with caches on).
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZAP_RAMLOG_H
#define ZAP_RAMLOG_H

#include <stdint.h>

#define ZAP_RL_MAGIC 0x31474f4c5250415aULL   /* "ZAPRLOG1" little endian */
#define ZAP_RL_VERSION 1
#define ZAP_RL_REC_MAGIC 0x4345525aU         /* "ZREC" */
#define ZAP_RL_HDR_SIZE 64
#define ZAP_RL_REC_SIZE 32

/* stage codes; 0x80 bit = failure */
enum zap_rl_stage {
	ZAP_RL_LOADER_ENTRY = 0x01,   /* arg: CurrentEL << 32 | MPIDR[31:0]; GRUB reached the loader */
	ZAP_RL_LOADER_REGION_OK = 0x02, /* arg: Zephyr region base (memory check passed) */
	ZAP_RL_LOADER_GOP = 0x03,     /* arg: framebuffer base, 0 = no usable GOP */
	ZAP_RL_LOADER_EBS_OK = 0x04,  /* arg: memory-map entries */
	ZAP_RL_LOADER_JUMP = 0x05,    /* arg: Zephyr entry */
	ZAP_RL_LOADER_REGION_FAIL = 0x82, /* arg: EFI status */
	ZAP_RL_LOADER_EBS_FAIL = 0x84,    /* arg: EFI status */
	ZAP_RL_LOADER_ABORT = 0x86,       /* 'q' pressed */
	ZAP_RL_LOADER_RESET = 0x87,       /* arg: reset type passed to ResetSystem */
	ZAP_RL_Z_EARLY_C = 0x10,      /* z_prep_c, MMU off; arg: CurrentEL */
	ZAP_RL_Z_GIC_UP = 0x11,       /* interrupt controller initialised; arg: GICD_TYPER */
	ZAP_RL_Z_CONSOLE = 0x12,      /* arg: 1 = framebuffer console active */
	ZAP_RL_Z_KERNEL_UP = 0x13,    /* POST_KERNEL done; arg: counter Hz */
	ZAP_RL_Z_CPU_ONLINE = 0x14,   /* arg: MPIDR (cpu field = logical id) */
	ZAP_RL_Z_MAIN = 0x15,         /* main() entered; arg: sample id */
	ZAP_RL_TEST = 0x20,           /* arg: test id << 48 | value (48 bits) */
	ZAP_RL_RESULT = 0x21,         /* arg: sample id << 32 | pass (1) / fail (0) */
	ZAP_RL_Z_FATAL = 0xb0,        /* arg: reason << 32 | ESR_EL1[31:0] */
	ZAP_RL_Z_FATAL_PC = 0xb1,     /* arg: ELR */
	ZAP_RL_Z_WATCHDOG = 0xb2,     /* arg: seconds; the run did not finish in time */
	ZAP_RL_RESET_REQ = 0x40,      /* arg: 1 warm (PSCI SYSTEM_RESET2), 2 cold (SYSTEM_RESET) */
	ZAP_RL_RESET_FAIL = 0xc0,     /* arg: return value */
};

/* sample ids for ZAP_RL_Z_MAIN / ZAP_RL_RESULT */
enum { ZAP_APP_HELLO = 1, ZAP_APP_SMP = 2, ZAP_APP_NEON = 3, ZAP_APP_XS = 4 };

struct zap_rl_hdr {
	uint64_t magic;
	uint32_t version;
	uint32_t rec_size;
	uint32_t capacity; /* records */
	uint32_t boot;     /* run counter, incremented by the loader */
	uint32_t next;     /* next sequence number (ring index = next % capacity) */
	uint32_t pad0;
	uint64_t cntfrq;
	uint64_t base;     /* physical address of this header */
	uint64_t pad1[2];
};

struct zap_rl_rec {
	uint32_t magic;
	uint32_t boot;
	uint32_t seq;
	uint16_t stage;
	uint8_t cpu;
	uint8_t sum;
	uint64_t cnt; /* CNTVCT_EL0 */
	uint64_t arg;
};

_Static_assert(sizeof(struct zap_rl_hdr) == ZAP_RL_HDR_SIZE, "header size");
_Static_assert(sizeof(struct zap_rl_rec) == ZAP_RL_REC_SIZE, "record size");

static inline void zap_rl_flush(const volatile void *p, unsigned long n)
{
	unsigned long a = (unsigned long)p & ~63UL, e = (unsigned long)p + n;

	for (; a < e; a += 64) {
		__asm__ volatile("dc civac, %0" : : "r"(a) : "memory");
	}
	__asm__ volatile("dsb sy" : : : "memory");
}

static inline uint64_t zap_rl_cnt(void)
{
	uint64_t v;

	__asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(v));
	return v;
}

/* (re)open the log: keep a valid header (boot + 1), else initialise; returns the boot number */
static inline uint32_t zap_rl_open(volatile struct zap_rl_hdr *h, uint64_t base, uint64_t size,
				   uint64_t cntfrq)
{
	uint32_t cap = (uint32_t)((size - ZAP_RL_HDR_SIZE) / ZAP_RL_REC_SIZE);

	if (h->magic != ZAP_RL_MAGIC || h->version != ZAP_RL_VERSION ||
	    h->rec_size != ZAP_RL_REC_SIZE || h->capacity != cap || h->base != base) {
		h->magic = ZAP_RL_MAGIC;
		h->version = ZAP_RL_VERSION;
		h->rec_size = ZAP_RL_REC_SIZE;
		h->capacity = cap;
		h->boot = 0;
		h->next = 0;
		h->base = base;
	}
	h->boot = h->boot + 1;
	h->cntfrq = cntfrq;
	zap_rl_flush(h, sizeof(*h));
	return h->boot;
}

static inline void zap_rl_fill(volatile struct zap_rl_hdr *h, uint32_t seq, uint16_t stage,
			       uint8_t cpu, uint64_t arg)
{
	volatile struct zap_rl_rec *r = (volatile struct zap_rl_rec *)((volatile uint8_t *)h +
		ZAP_RL_HDR_SIZE + (uint64_t)(seq % h->capacity) * ZAP_RL_REC_SIZE);
	struct zap_rl_rec t;
	const uint8_t *b = (const uint8_t *)&t;
	uint8_t s = 0;

	t.magic = ZAP_RL_REC_MAGIC;
	t.boot = h->boot;
	t.seq = seq;
	t.stage = stage;
	t.cpu = cpu;
	t.sum = 0;
	t.cnt = zap_rl_cnt();
	t.arg = arg;
	for (unsigned int i = 0; i < sizeof(t); i++) {
		s = (uint8_t)(s + b[i]);
	}
	t.sum = (uint8_t)(0x100 - s);
	/* aligned 64-bit stores only (valid with the MMU off, where memory is Device) */
	volatile uint64_t *d = (volatile uint64_t *)r;
	const uint64_t *src = (const uint64_t *)&t;

	d[0] = src[0];
	d[1] = src[1];
	d[2] = src[2];
	d[3] = src[3];
	zap_rl_flush(r, sizeof(*r));
}

/* single writer (loader, Zephyr before the MMU is on) */
static inline void zap_rl_put(volatile struct zap_rl_hdr *h, uint16_t stage, uint8_t cpu,
			      uint64_t arg)
{
	if (h == 0 || h->magic != ZAP_RL_MAGIC) {
		return;
	}
	uint32_t seq = h->next;

	h->next = seq + 1;
	zap_rl_flush(&h->next, 4);
	zap_rl_fill(h, seq, stage, cpu, arg);
}

/* any CPU, caches and MMU on */
static inline void zap_rl_put_mt(volatile struct zap_rl_hdr *h, uint16_t stage, uint8_t cpu,
				 uint64_t arg)
{
	if (h == 0 || h->magic != ZAP_RL_MAGIC) {
		return;
	}
	uint32_t seq = __atomic_fetch_add((uint32_t *)&h->next, 1, __ATOMIC_SEQ_CST);

	zap_rl_flush(&h->next, 4);
	zap_rl_fill(h, seq, stage, cpu, arg);
}

#endif /* ZAP_RAMLOG_H */
