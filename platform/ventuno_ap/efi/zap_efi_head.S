/*
 * PE/COFF + arm64 Image header for the VENTUNO Q Zephyr loader.
 *
 * The file is laid out like its memory image (FileAlignment = SectionAlignment = 4 KiB, no
 * relocations, position-independent code), the same trick as Linux arch/arm64/kernel/efi-header.S,
 * so it can be started three ways:
 *   - UEFI LoadImage/StartImage (GRUB "chainloader", UEFI shell): PE entry point efi_entry;
 *   - GRUB "linux" (GRUB 2.12 accepts only PE images on arm64-efi and calls the PE entry point);
 *   - a raw arm64 Image boot (QEMU -kernel, U-Boot booti): offset 0, MMU off, x0 = DTB.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

	.section .head, "ax"
	.globl	_head
_head:
	/* "MZ" signature that is also a harmless instruction (ccmp x18, #0, #0xd, pl) */
	.inst	0xfa405a4d
	b	raw_entry
	.quad	0			/* text_offset */
	.quad	_image_size		/* image_size */
	.quad	0xa			/* flags: LE, 4K pages, place anywhere */
	.quad	0, 0, 0			/* res2..res4 */
	.ascii	"ARM\x64"		/* arm64 Image magic */
	.long	pe_header - _head	/* DOS e_lfanew: offset of the PE header */

pe_header:
	.ascii	"PE\0\0"
	.short	0xaa64			/* Machine: ARM64 */
	.short	2			/* NumberOfSections */
	.long	0			/* TimeDateStamp */
	.long	0			/* PointerToSymbolTable */
	.long	0			/* NumberOfSymbols */
	.short	section_table - optional_header	/* SizeOfOptionalHeader */
	.short	0x0206			/* EXECUTABLE_IMAGE | LINE_NUMS_STRIPPED | DEBUG_STRIPPED */

optional_header:
	.short	0x20b			/* PE32+ */
	.byte	0x02, 0x14		/* linker version */
	.long	_text_size		/* SizeOfCode */
	.long	_data_size		/* SizeOfInitializedData */
	.long	0			/* SizeOfUninitializedData */
	.long	efi_entry	/* AddressOfEntryPoint */
	.long	_text_start	/* BaseOfCode */

	.quad	0			/* ImageBase */
	.long	0x1000			/* SectionAlignment */
	.long	0x1000			/* FileAlignment */
	.short	0, 0			/* OS version */
	.short	0, 0			/* image version */
	.short	0, 0			/* subsystem version */
	.long	0			/* Win32VersionValue */
	.long	_image_size		/* SizeOfImage */
	.long	_text_start	/* SizeOfHeaders */
	.long	0			/* CheckSum */
	.short	0xa			/* Subsystem: EFI application */
	.short	0			/* DllCharacteristics */
	.quad	0, 0, 0, 0		/* stack / heap reserve and commit */
	.long	0			/* LoaderFlags */
	.long	(section_table - data_dirs) / 8	/* NumberOfRvaAndSizes */
data_dirs:
	.quad	0			/* export */
	.quad	0			/* import */
	.quad	0			/* resource */
	.quad	0			/* exception */
	.quad	0			/* certificate */
	.quad	0			/* base relocation: none, the code is position independent */

section_table:
	.ascii	".text\0\0\0"
	.long	_text_size		/* VirtualSize */
	.long	_text_start	/* VirtualAddress */
	.long	_text_size		/* SizeOfRawData */
	.long	_text_start	/* PointerToRawData */
	.long	0, 0
	.short	0, 0
	.long	0x60000020		/* CODE | EXECUTE | READ */

	.ascii	".data\0\0\0"
	.long	_data_size
	.long	_data_start
	.long	_data_size
	.long	_data_start
	.long	0, 0
	.short	0, 0
	.long	0xc0000040		/* INITIALIZED_DATA | READ | WRITE */

	.balign	0x1000

/* ---------------------------------------------------------------------------------------- */
	.text

/* UEFI entry: x0 = ImageHandle, x1 = SystemTable, MMU on, boot services active */
	.globl	efi_entry
	.type	efi_entry, %function
efi_entry:
	stp	x29, x30, [sp, #-16]!
	mov	x29, sp
	bl	efi_main		/* returns only on failure; back to the caller (GRUB) */
	ldp	x29, x30, [sp], #16
	ret
	.size	efi_entry, . - efi_entry

/* raw arm64 Image entry: x0 = DTB, MMU off, no stack */
	.type	raw_entry, %function
raw_entry:
	msr	daifset, #0xf
	adrp	x1, raw_stack_top
	add	x1, x1, :lo12:raw_stack_top
	mov	sp, x1
	bl	raw_main		/* does not return */
1:	wfe
	b	1b
	.size	raw_entry, . - raw_entry

/*
 * zap_jump(entry, region_base, region_size, log_base, log_size): clean + invalidate the Zephyr
 * region and the RAM log region to the point of coherency, turn the MMU and caches off at the
 * current EL, invalidate the I-cache and branch to entry with interrupts masked. Uses no stack
 * after the SCTLR write (the code stays reachable because UEFI maps RAM 1:1).
 */
	.globl	zap_jump
	.type	zap_jump, %function
zap_jump:
	msr	daifset, #0xf
	mov	x9, x0
	mrs	x10, ctr_el0
	ubfx	x10, x10, #16, #4	/* DminLine: log2(words) */
	mov	x11, #4
	lsl	x11, x11, x10		/* D-cache line size in bytes */
	sub	x5, x11, #1
	bic	x6, x1, x5
	add	x7, x1, x2
1:	dc	civac, x6
	add	x6, x6, x11
	cmp	x6, x7
	b.lo	1b
	cbz	x4, 4f
	bic	x6, x3, x5
	add	x7, x3, x4
5:	dc	civac, x6
	add	x6, x6, x11
	cmp	x6, x7
	b.lo	5b
4:	dsb	sy
	mrs	x8, CurrentEL
	cmp	x8, #(2 << 2)
	b.eq	2f
	mrs	x8, sctlr_el1
	bic	x8, x8, #(1 << 0)	/* M */
	bic	x8, x8, #(1 << 2)	/* C */
	bic	x8, x8, #(1 << 12)	/* I */
	msr	sctlr_el1, x8
	isb
	b	3f
2:	mrs	x8, sctlr_el2
	bic	x8, x8, #(1 << 0)
	bic	x8, x8, #(1 << 2)
	bic	x8, x8, #(1 << 12)
	msr	sctlr_el2, x8
	isb
3:	ic	iallu
	dsb	sy
	isb
	mov	x0, xzr
	mov	x1, xzr
	mov	x2, xzr
	mov	x3, xzr
	br	x9
	.size	zap_jump, . - zap_jump

	.data
	.balign	16
raw_stack:
	.space	8192
raw_stack_top:
