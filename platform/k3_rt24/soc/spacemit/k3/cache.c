/*
 * D-cache maintenance for the RT24 (CVA6-derived core).
 * SPDX-License-Identifier: Apache-2.0
 *
 * The RT24 data cache keeps writes to DDR from reaching memory that the AP
 * reads: on the first board load (2026-11-28) the resource table carried our
 * image, but the shared-memory log header written by RT24 #1 was still zero in
 * DDR, seen from Linux. CVA6 has no range operations. A FENCE makes its
 * D-cache write back and invalidate all lines, and that is also what ESOS's
 * cache hooks do (libcpu/risc-v/spacemit riscv-cache.c: every operation is a
 * fence). So every range operation here is a full flush + invalidate.
 */
#include <zephyr/kernel.h>
#include <zephyr/arch/cache.h>

static inline void k3_fence(void)
{
	__asm__ volatile("fence rw, rw" ::: "memory");
	__asm__ volatile("fence" ::: "memory");
}

void arch_dcache_enable(void) {}
void arch_dcache_disable(void) {}
int arch_dcache_flush_all(void) { k3_fence(); return 0; }
int arch_dcache_invd_all(void) { k3_fence(); return 0; }
int arch_dcache_flush_and_invd_all(void) { k3_fence(); return 0; }
int arch_dcache_flush_range(void *addr, size_t size) { ARG_UNUSED(addr); ARG_UNUSED(size); k3_fence(); return 0; }
int arch_dcache_invd_range(void *addr, size_t size) { ARG_UNUSED(addr); ARG_UNUSED(size); k3_fence(); return 0; }
int arch_dcache_flush_and_invd_range(void *addr, size_t size) { ARG_UNUSED(addr); ARG_UNUSED(size); k3_fence(); return 0; }
size_t arch_dcache_line_size_get(void) { return 64; }
void arch_icache_enable(void) {}
void arch_icache_disable(void) {}
int arch_icache_flush_all(void) { __asm__ volatile("fence.i" ::: "memory"); return 0; }
int arch_icache_invd_all(void) { __asm__ volatile("fence.i" ::: "memory"); return 0; }
int arch_icache_flush_and_invd_all(void) { __asm__ volatile("fence.i" ::: "memory"); return 0; }
int arch_icache_flush_range(void *a, size_t s) { ARG_UNUSED(a); ARG_UNUSED(s); __asm__ volatile("fence.i" ::: "memory"); return 0; }
int arch_icache_invd_range(void *a, size_t s) { ARG_UNUSED(a); ARG_UNUSED(s); __asm__ volatile("fence.i" ::: "memory"); return 0; }
int arch_icache_flush_and_invd_range(void *a, size_t s) { ARG_UNUSED(a); ARG_UNUSED(s); __asm__ volatile("fence.i" ::: "memory"); return 0; }
size_t arch_icache_line_size_get(void) { return 64; }
void arch_cache_init(void) {}
