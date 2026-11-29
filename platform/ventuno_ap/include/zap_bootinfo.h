/*
 * Boot information the VENTUNO Q EFI loader (efi/zap_efi.c) leaves for Zephyr at a fixed physical
 * address (devicetree node compatible "zap,efi-bootinfo"). Shared by the loader and the Zephyr
 * console driver; plain C, no Zephyr headers.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZAP_BOOTINFO_H
#define ZAP_BOOTINFO_H

#include <stdint.h>

#define ZAP_BOOTINFO_MAGIC 0x31544f4f4250415aULL /* "ZAPBOOT1" little endian */
#define ZAP_BOOTINFO_VERSION 1

/* fb_format */
#define ZAP_FB_NONE 0
#define ZAP_FB_RGBX 1 /* byte 0 = red   (GOP PixelRedGreenBlueReserved8BitPerColor) */
#define ZAP_FB_BGRX 2 /* byte 0 = blue  (GOP PixelBlueGreenRedReserved8BitPerColor) */
#define ZAP_FB_MASK 3 /* GOP PixelBitMask, 32 bpp, masks below */

/* flags */
#define ZAP_BI_FB_VALID BIT_ULL_ZAP(0)
#define ZAP_BI_EFI_BOOT BIT_ULL_ZAP(1)  /* entered through the PE entry point (UEFI) */
#define ZAP_BI_EBS_DONE BIT_ULL_ZAP(2)  /* ExitBootServices succeeded */
#define ZAP_BI_RAW_BOOT BIT_ULL_ZAP(3)  /* entered at offset 0 (Linux arm64 boot protocol) */
#define ZAP_BI_LOG_OK BIT_ULL_ZAP(4)    /* RAM log region reserved and opened (zap_ramlog.h) */
#define BIT_ULL_ZAP(n) (1ULL << (n))

struct zap_bootinfo {
	uint64_t magic;
	uint32_t version;
	uint32_t size;
	uint64_t flags;
	/* framebuffer left by UEFI GOP */
	uint64_t fb_base;
	uint64_t fb_size;
	uint32_t fb_width;
	uint32_t fb_height;
	uint32_t fb_stride; /* pixels per scan line */
	uint32_t fb_format;
	uint32_t fb_mask_r, fb_mask_g, fb_mask_b, fb_mask_x;
	uint32_t gop_mode, gop_max_mode;
	/* timing, arch counter (CNTVCT_EL0) values */
	uint64_t cntfrq;
	uint64_t cnt_entry;     /* loader entry */
	uint64_t cnt_ebs;       /* after ExitBootServices */
	uint64_t cnt_jump;      /* just before the jump to Zephyr */
	/* environment */
	uint64_t mpidr;         /* CPU the loader ran on */
	uint64_t current_el;    /* CurrentEL >> 2 at loader entry */
	uint64_t region_base;   /* region the loader reserved (AllocatePages) */
	uint64_t region_size;
	uint64_t payload_size;
	uint64_t efi_systab;
	uint32_t fw_revision;
	uint32_t mmap_entries;
	char fw_vendor[48];     /* ASCII copy of SystemTable->FirmwareVendor */
	uint64_t ram_conventional_pages; /* EfiConventionalMemory pages in the final map */
	uint64_t log_base;      /* RAM log region (valid with ZAP_BI_LOG_OK) */
	uint64_t log_size;
	uint32_t log_boot;      /* run number the loader opened */
	uint32_t pad_log;
};

#endif /* ZAP_BOOTINFO_H */
