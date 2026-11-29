/*
 * SpacemiT K3 application cores: image header and first-instruction hook.
 * SPDX-License-Identifier: Apache-2.0
 *
 * 1. A RISC-V Linux "Image" header at the very start of zephyr.bin, so the
 *    board's U-Boot (2022.10, S-mode, no bootelf) can start the image with
 *    `booti`, which enters with a0 = boot hart id, a1 = FDT
 *    (arch/riscv/lib/bootm.c boot_jump_linux). Layout per Linux
 *    Documentation/arch/riscv/boot-image-header.rst; U-Boot checks only
 *    magic2 "RSC\x05" at offset 56 and a non-zero image_size
 *    (arch/riscv/lib/image.c booti_setup). code0/code1 jump to __start.
 *
 * 2. soc_reset_hook, called by __start (soc/common/riscv-privileged/vector.S)
 *    before stvec is set or any C runs, with a0 = hart id, a1 = opaque:
 *    - optional early marker on the SBI debug console;
 *    - stop with a message if the image does not run at its link address
 *      (booti relocates to gd->ram_base + text_offset);
 *    - boot-hart hand-off: Zephyr's S-mode SMP code assumes the first hart to
 *      enter is CONFIG_RV_BOOT_HART (arch/riscv/core/reset.S parks any other
 *      hart as a secondary). If the first entry is on another hart (QEMU's
 *      OpenSBI picks a random boot hart), start CONFIG_RV_BOOT_HART at
 *      __start through SBI HSM and stop this hart. Zephyr later restarts it
 *      as a secondary through pm_cpu_on (SBI HSM hart_start).
 * Registers: a0/a1/ra are preserved; s2-s4 and t0-t6 are used (no C frame
 * exists yet, and an HSM-started hart has no valid sp, so no stack is used).
 */
#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>

#define SBI_EXT_HSM   0x48534D
#define SBI_EXT_DBCN  0x4442434E

	.section .k3ap_image_header, "ax"
	.balign 8
	.globl __k3ap_image_header
__k3ap_image_header:
	.option push
	.option norvc
1:	auipc t0, %pcrel_hi(__start)		/* code0 */
	jalr x0, %pcrel_lo(1b)(t0)		/* code1 */
	.option pop
	.dword CONFIG_K3AP_IMAGE_TEXT_OFFSET	/* text_offset */
	.dword __kernel_ram_end - __k3ap_image_header /* image_size, incl. bss/noinit */
	.dword 0				/* flags: little endian */
	.word 0x00000002			/* header version 0.2 */
	.word 0					/* res1 */
	.dword 0				/* res2 */
	.ascii "RISCV\0\0\0"			/* magic (deprecated) */
	.ascii "RSC\x05"			/* magic2 */
	.word 0					/* res3 */

	.section .data.k3ap_entry, "aw"
	.balign 8
	.globl k3ap_entry_claimed
k3ap_entry_claimed:
	.dword 0
	.globl k3ap_entry_hart
k3ap_entry_hart:
	.dword -1
k3ap_link_addr:
	.dword __k3ap_image_header

	.section .rodata.k3ap_entry, "a"
k3ap_msg_entry:
	.asciz "\r\nk3ap: entry hart "
k3ap_msg_handoff:
	.asciz " -> starting boot hart via SBI HSM\r\n"
k3ap_msg_badaddr:
	.asciz "\r\nk3ap: FATAL image not at its link address (check booti text_offset / bdinfo ram base); stopping\r\n"
k3ap_msg_nl:
	.asciz "\r\n"

/* putc_t3: write the byte in t3 via DBCN write_byte (clobbers a0-a1, a6-a7). */
.macro putc_t3
	mv a0, t3
	li a6, 2
	li a7, SBI_EXT_DBCN
	ecall
.endm

/* puts: write the NUL-terminated string at \sym byte by byte. */
.macro puts sym
	lla t4, \sym
98:	lbu t3, 0(t4)
	beqz t3, 99f
	putc_t3
	addi t4, t4, 1
	j 98b
99:
.endm

/* puthex2: two hex digits of the value in \reg (0..255). */
.macro puthex2 reg
	srli t3, \reg, 4
	andi t3, t3, 0xf
	addi t3, t3, '0'
	li t5, '9'
	ble t3, t5, 96f
	addi t3, t3, 'a' - '0' - 10
96:	putc_t3
	andi t3, \reg, 0xf
	addi t3, t3, '0'
	li t5, '9'
	ble t3, t5, 97f
	addi t3, t3, 'a' - '0' - 10
97:	putc_t3
.endm

GTEXT(soc_reset_hook)
SECTION_FUNC(TEXT, soc_reset_hook)
	mv s2, a0			/* hart id */
	mv s3, a1			/* opaque (FDT from booti / OpenSBI) */
	mv s4, ra
	fence.i

	/* Secondary harts started by Zephyr (pm_cpu_on) take the fast path. */
	lla t0, k3ap_entry_claimed
	ld t1, 0(t0)
	bnez t1, .Lout

#ifdef CONFIG_K3AP_EARLY_BANNER
	puts k3ap_msg_entry
	puthex2 s2
#endif

	/* Run address == link address? Both values below are PC-relative
	 * reads, so a relocated image sees the link address in k3ap_link_addr
	 * and its own address from lla. */
	lla t0, __k3ap_image_header
	ld t1, k3ap_link_addr
	beq t0, t1, .Laddr_ok
	puts k3ap_msg_badaddr
	j .Lstop

.Laddr_ok:
	lla t0, k3ap_entry_claimed
	li t1, 1
	sd t1, 0(t0)
	lla t0, k3ap_entry_hart
	sd s2, 0(t0)
	fence rw, rw

	li t2, CONFIG_RV_BOOT_HART
	beq s2, t2, .Lboot_hart

	/* First entry on a non-boot hart: hand off. */
#ifdef CONFIG_K3AP_EARLY_BANNER
	puts k3ap_msg_handoff
#endif
	li a0, CONFIG_RV_BOOT_HART	/* hartid */
	lla a1, __start			/* start_addr */
	mv a2, s3			/* opaque */
	li a6, 0			/* HART_START */
	li a7, SBI_EXT_HSM
	ecall
.Lstop:
	li a6, 1			/* HART_STOP */
	li a7, SBI_EXT_HSM
	ecall
1:	wfi
	j 1b

.Lboot_hart:
#ifdef CONFIG_K3AP_EARLY_BANNER
	puts k3ap_msg_nl
#endif
.Lout:
	mv a0, s2
	mv a1, s3
	mv ra, s4
	ret
