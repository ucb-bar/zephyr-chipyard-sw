/*
 * SpacemiT K3 application cores (S-mode Zephyr): SBI and vector helpers.
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef K3AP_H_
#define K3AP_H_

#include <stdint.h>
#include <zephyr/arch/riscv/csr.h>

#define K3AP_SBI_EXT_BASE 0x10
#define K3AP_SBI_EXT_DBCN 0x4442434E
#define K3AP_SBI_EXT_HSM  0x48534D
#define K3AP_SBI_EXT_TIME 0x54494D45
#define K3AP_SBI_EXT_IPI  0x735049

#define K3AP_MVENDORID_SPACEMIT 0x710

struct k3ap_sbiret {
	long error;
	long value;
};

static inline struct k3ap_sbiret k3ap_sbi_call(unsigned long ext, unsigned long fid,
					       unsigned long arg0, unsigned long arg1,
					       unsigned long arg2)
{
	register unsigned long a0 __asm__("a0") = arg0;
	register unsigned long a1 __asm__("a1") = arg1;
	register unsigned long a2 __asm__("a2") = arg2;
	register unsigned long a6 __asm__("a6") = fid;
	register unsigned long a7 __asm__("a7") = ext;

	__asm__ volatile("ecall" : "+r"(a0), "+r"(a1) : "r"(a2), "r"(a6), "r"(a7) : "memory");
	return (struct k3ap_sbiret){.error = (long)a0, .value = (long)a1};
}

/* SBI base extension: spec version (fid 0), impl id/version (1, 2),
 * probe_extension (3), mvendorid/marchid/mimpid (4, 5, 6). */
static inline long k3ap_sbi_base(unsigned long fid, unsigned long arg)
{
	return k3ap_sbi_call(K3AP_SBI_EXT_BASE, fid, arg, 0, 0).value;
}
static inline long k3ap_sbi_probe(unsigned long ext) { return k3ap_sbi_base(3, ext); }
static inline unsigned long k3ap_mvendorid(void) { return (unsigned long)k3ap_sbi_base(4, 0); }
static inline unsigned long k3ap_marchid(void) { return (unsigned long)k3ap_sbi_base(5, 0); }
static inline unsigned long k3ap_mimpid(void) { return (unsigned long)k3ap_sbi_base(6, 0); }

/* HSM hart_get_status: 0 started, 1 stopped, 2 start pending, ... */
static inline long k3ap_hart_status(unsigned long hartid)
{
	struct k3ap_sbiret r = k3ap_sbi_call(K3AP_SBI_EXT_HSM, 2, hartid, 0, 0);

	return r.error ? r.error : r.value;
}

/* Hart id of the CPU running the caller (S-mode cannot read mhartid). */
#include <zephyr/kernel.h>
static inline unsigned long k3ap_hartid(void)
{
#ifdef CONFIG_SMP
	return arch_curr_cpu()->arch.hartid;
#else
	return CONFIG_RV_BOOT_HART;
#endif
}

/* Hart id the image was first entered on (before any boot-hart hand-off). */
extern volatile long k3ap_entry_hart;

/*
 * Vector state. Zephyr (4.5) has no RISC-V vector context support: the kernel
 * is built without V, threads are born with sstatus.VS = Off, and each
 * exception saves/restores the interrupted thread's sstatus. So a thread that
 * uses V sets VS itself before each vector section; interrupts then return to
 * it with VS intact, and ISRs (no V code) leave the V registers alone. Run at
 * most one vector-using thread per hart (pin it), and do not block inside a
 * vector section. Vector FP (vfcvt etc.) also needs FS != Off: CONFIG_FPU
 * without FPU_SHARING gives every thread FS = Initial.
 */
#define K3AP_SSTATUS_VS_MASK  (3UL << 9)
#define K3AP_SSTATUS_VS_INIT  (1UL << 9)
static inline void k3ap_vector_enable(void)
{
	csr_set(sstatus, K3AP_SSTATUS_VS_INIT);
}
static inline unsigned long k3ap_vlenb(void)
{
	unsigned long v;

	__asm__ volatile(".option push\n.option arch, +v\ncsrr %0, vlenb\n.option pop" : "=r"(v));
	return v;
}

/* End of a test image.
 * - Models (CONFIG_K3AP_EXIT_POWEROFF): SBI SRST shutdown, so QEMU/Spike exit.
 * - Board with CONFIG_K3AP_EXIT_REBOOT_DELAY_S > 0: wait that long, then SBI
 *   SRST cold reboot; the board comes back up through the default boot
 *   (Linux) with nobody at the power switch.
 * - Otherwise return: the harts idle and the board stays in Zephyr until
 *   power-cycled. */
static inline void k3ap_test_exit(int status)
{
#if defined(CONFIG_K3AP_EXIT_POWEROFF)
	(void)k3ap_sbi_call(0x53525354, 0, 0 /* shutdown */, status ? 1 : 0, 0);
#elif CONFIG_K3AP_EXIT_REBOOT_DELAY_S > 0
	printk("k3ap: test done (status %d); cold reboot via SBI SRST in %d s -> default boot "
	       "(Linux)\n", status, CONFIG_K3AP_EXIT_REBOOT_DELAY_S);
	k_sleep(K_SECONDS(CONFIG_K3AP_EXIT_REBOOT_DELAY_S));
	printk("k3ap: rebooting\n");
	(void)k3ap_sbi_call(0x53525354, 0, 1 /* cold reboot */, 0, 0);
	printk("k3ap: SRST reboot returned; power-cycle the board\n");
#else
	ARG_UNUSED(status);
#endif
}

#endif /* K3AP_H_ */
