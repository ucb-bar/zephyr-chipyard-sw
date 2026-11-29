/*
 * VENTUNO Q Zephyr loader (EFI application). Started by GRUB ("chainloader" or "linux") at EL1
 * under Gunyah, it
 *   1. prints what it sees on the UEFI console (HDMI and/or the debug UART),
 *   2. reads the GOP framebuffer (base, size, resolution, stride, pixel format),
 *   3. reserves the Zephyr region with AllocatePages(AllocateAddress) -- if any part of it is in
 *      use it prints the free ranges and returns to GRUB instead of overwriting anything,
 *   4. gives the operator 3 s to press 'q' (back to GRUB),
 *   5. copies the embedded zephyr.bin to its link address, fills struct zap_bootinfo,
 *   6. calls ExitBootServices, turns the MMU off and jumps to Zephyr.
 * Nothing is written outside the reserved region; no UEFI variable, boot entry or partition is
 * touched. All code is position independent (no relocations): build with -fpie
 * -mgeneral-regs-only -mstrict-align and link with zap_efi.ld.
 *
 * Build-time constants (-D): ZAP_LOAD_ADDR, ZAP_REGION_SIZE, ZAP_BOOTINFO_ADDR, ZAP_ENTRY,
 * ZAP_BUILD_TAG (string), ZAP_LOG_ADDR / ZAP_LOG_SIZE (RAM log, 0 = none), ZAP_FAIL_RESET
 * (1: on a failure after the log is open, log it and warm-reset through ResetSystem instead of
 * returning to GRUB; needed when nobody can see the screen).
 *
 * RAM log (include/zap_ramlog.h): the loader reserves the log region with
 * AllocatePages(AllocateAddress) before writing it, opens it (boot counter + 1) and records
 * ENTRY, GOP, REGION_OK / REGION_FAIL, EBS_OK / EBS_FAIL and JUMP, each cleaned to DRAM.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "efi_min.h"
#include "zap_bootinfo.h"
#include "zap_ramlog.h"

#ifndef ZAP_LOG_SIZE
#define ZAP_LOG_ADDR 0ULL
#define ZAP_LOG_SIZE 0ULL
#endif
#ifndef ZAP_FAIL_RESET
#define ZAP_FAIL_RESET 1
#endif

#ifndef ZAP_BUILD_TAG
#define ZAP_BUILD_TAG "dev"
#endif

#define HIDDEN __attribute__((visibility("hidden")))
extern const uint8_t zap_payload_start[] HIDDEN, zap_payload_end[] HIDDEN;
extern void zap_jump(uint64_t entry, uint64_t base, uint64_t size, uint64_t log_base,
		     uint64_t log_size) HIDDEN __attribute__((noreturn));

static EFI_SYSTEM_TABLE *ST;
static EFI_BOOT_SERVICES *BS;
/* final memory map, in .data so the loader never allocates between GetMemoryMap and EBS */
static uint8_t mmap_buf[64 * 1024] __attribute__((aligned(16))) = {1};

void *memcpy(void *d, const void *s, size_t n)
{
	uint8_t *dd = d;
	const uint8_t *ss = s;

	if ((((uintptr_t)dd | (uintptr_t)ss) & 7) == 0) {
		for (; n >= 8; n -= 8, dd += 8, ss += 8) {
			*(uint64_t *)dd = *(const uint64_t *)ss;
		}
	}
	while (n--) {
		*dd++ = *ss++;
	}
	return d;
}

void *memset(void *d, int c, size_t n)
{
	uint8_t *dd = d;

	while (n--) {
		*dd++ = (uint8_t)c;
	}
	return d;
}

/* boot-progress square k (24 x 24 px) in the top-right corner of the GOP framebuffer; Zephyr's
 * soc_prep_hook paints k = 1 and the console clears the screen once it is up, so a square left on
 * the screen tells how far the boot got (see DEPLOY.md)
 */
static void progress_square(const struct zap_bootinfo *bi, int k, uint32_t rgb)
{
	if (!(bi->flags & ZAP_BI_FB_VALID) || bi->fb_width < 200) {
		return;
	}
	uint32_t r = (rgb >> 16) & 0xff, g = (rgb >> 8) & 0xff, b = rgb & 0xff;
	uint32_t p = bi->fb_format == ZAP_FB_RGBX ? (r | g << 8 | b << 16) : (b | g << 8 | r << 16);
	volatile uint32_t *fb = (volatile uint32_t *)(uintptr_t)bi->fb_base;
	uint32_t x0 = bi->fb_width - 32 * (uint32_t)(k + 1);

	for (uint32_t y = 8; y < 32; y++) {
		for (uint32_t x = x0; x < x0 + 24; x++) {
			fb[(uint64_t)y * bi->fb_stride + x] = p;
		}
	}
}

static inline uint64_t cntvct(void)
{
	uint64_t v;

	__asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(v));
	return v;
}

static inline uint64_t cntfrq(void)
{
	uint64_t v;

	__asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
	return v;
}

static inline uint64_t mpidr(void)
{
	uint64_t v;

	__asm__ volatile("mrs %0, mpidr_el1" : "=r"(v));
	return v;
}

static inline uint64_t current_el(void)
{
	uint64_t v;

	__asm__ volatile("mrs %0, CurrentEL" : "=r"(v));
	return v >> 2;
}

/* ---- UEFI console output (ASCII -> UCS-2, "\n" -> "\r\n") ---- */
static void say(const char *s)
{
	CHAR16 buf[96];
	int n = 0;

	if (ST == NULL || ST->ConOut == NULL) {
		return;
	}
	while (*s) {
		if (*s == '\n') {
			buf[n++] = '\r';
		}
		buf[n++] = (CHAR16)(uint8_t)*s++;
		if (n >= 90) {
			buf[n] = 0;
			ST->ConOut->OutputString(ST->ConOut, buf);
			n = 0;
		}
	}
	buf[n] = 0;
	ST->ConOut->OutputString(ST->ConOut, buf);
}

static void sayx(uint64_t v)
{
	char b[19];
	int i;

	b[0] = '0';
	b[1] = 'x';
	for (i = 0; i < 16; i++) {
		unsigned int d = (v >> (60 - 4 * i)) & 0xf;

		b[2 + i] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
	}
	b[18] = 0;
	say(b);
}

static void sayu(uint64_t v)
{
	char b[24];
	int i = 23;

	b[i] = 0;
	do {
		b[--i] = (char)('0' + v % 10);
		v /= 10;
	} while (v && i > 0);
	say(&b[i]);
}

static const char *mtype(uint32_t t)
{
	switch (t) {
	case 0: return "Reserved";
	case 1: return "LoaderCode";
	case 2: return "LoaderData";
	case 3: return "BSCode";
	case 4: return "BSData";
	case 5: return "RTCode";
	case 6: return "RTData";
	case 7: return "Conventional";
	case 8: return "Unusable";
	case 9: return "ACPIRecl";
	case 10: return "ACPINVS";
	case 11: return "MMIO";
	case 12: return "MMIOPort";
	default: return "other";
	}
}

/* fetch the current memory map into mmap_buf; returns entry count or -1 */
static int get_mmap(UINTN *key, UINTN *dsize)
{
	UINTN size = sizeof(mmap_buf);
	uint32_t dver;

	if (BS->GetMemoryMap(&size, (EFI_MEMORY_DESCRIPTOR *)mmap_buf, key, dsize, &dver) != EFI_SUCCESS) {
		return -1;
	}
	return (int)(size / *dsize);
}

/* print the map entries that overlap [base, base+size) and the conventional ranges big enough */
static void explain_region(uint64_t base, uint64_t size)
{
	UINTN key, dsize;
	int n = get_mmap(&key, &dsize);

	if (n < 0) {
		say("  (GetMemoryMap failed)\n");
		return;
	}
	say("  map entries overlapping the region:\n");
	for (int i = 0; i < n; i++) {
		EFI_MEMORY_DESCRIPTOR *d = (EFI_MEMORY_DESCRIPTOR *)(mmap_buf + i * dsize);
		uint64_t s = d->PhysicalStart, e = s + d->NumberOfPages * 4096;

		if (s < base + size && e > base) {
			say("    ");
			sayx(s);
			say("-");
			sayx(e);
			say(" ");
			say(mtype(d->Type));
			say("\n");
		}
	}
	say("  conventional ranges >= region size:\n");
	for (int i = 0; i < n; i++) {
		EFI_MEMORY_DESCRIPTOR *d = (EFI_MEMORY_DESCRIPTOR *)(mmap_buf + i * dsize);

		if (d->Type == EfiConventionalMemory && d->NumberOfPages * 4096 >= size) {
			say("    ");
			sayx(d->PhysicalStart);
			say(" +");
			sayu(d->NumberOfPages * 4096 >> 20);
			say(" MiB\n");
		}
	}
}

/* wait up to ms for a key; returns the key char, 0 on timeout */
static CHAR16 wait_key(unsigned int ms)
{
	EFI_INPUT_KEY k;

	if (ST->ConIn == NULL) {
		BS->Stall(ms * 1000ULL);
		return 0;
	}
	for (unsigned int t = 0; t < ms; t += 10) {
		if (ST->ConIn->ReadKeyStroke(ST->ConIn, &k) == EFI_SUCCESS) {
			return k.UnicodeChar ? k.UnicodeChar : (CHAR16)0xffff;
		}
		BS->Stall(10000);
	}
	return 0;
}

static void copy_vendor(struct zap_bootinfo *bi)
{
	const CHAR16 *v = ST->FirmwareVendor;
	unsigned int i = 0;

	if (v != NULL) {
		for (; v[i] && i < sizeof(bi->fw_vendor) - 1; i++) {
			bi->fw_vendor[i] = (char)(v[i] < 0x80 ? v[i] : '?');
		}
	}
	bi->fw_vendor[i] = 0;
}

static void read_gop(struct zap_bootinfo *bi)
{
	static const EFI_GUID gop_guid = {0x9042a9de, 0x23dc, 0x4a38,
					  {0x96, 0xfb, 0x7a, 0xde, 0xd0, 0x80, 0x51, 0x6a}};
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop = NULL;

	if (BS->LocateProtocol(&gop_guid, NULL, (void **)&gop) != EFI_SUCCESS || gop == NULL ||
	    gop->Mode == NULL || gop->Mode->Info == NULL) {
		say("GOP: none (no framebuffer; HDMI console off, UART only)\n");
		return;
	}
	EFI_GRAPHICS_OUTPUT_PROTOCOL_MODE *m = gop->Mode;
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *in = m->Info;

	bi->fb_base = m->FrameBufferBase;
	bi->fb_size = m->FrameBufferSize;
	bi->fb_width = in->HorizontalResolution;
	bi->fb_height = in->VerticalResolution;
	bi->fb_stride = in->PixelsPerScanLine;
	bi->gop_mode = m->Mode;
	bi->gop_max_mode = m->MaxMode;
	switch (in->PixelFormat) {
	case PixelRedGreenBlueReserved8BitPerColor:
		bi->fb_format = ZAP_FB_RGBX;
		break;
	case PixelBlueGreenRedReserved8BitPerColor:
		bi->fb_format = ZAP_FB_BGRX;
		break;
	case PixelBitMask:
		bi->fb_format = ZAP_FB_MASK;
		bi->fb_mask_r = in->RedMask;
		bi->fb_mask_g = in->GreenMask;
		bi->fb_mask_b = in->BlueMask;
		bi->fb_mask_x = in->ReservedMask;
		break;
	default:
		bi->fb_format = ZAP_FB_NONE;
		break;
	}
	say("GOP: mode ");
	sayu(m->Mode);
	say("/");
	sayu(m->MaxMode);
	say(" ");
	sayu(bi->fb_width);
	say("x");
	sayu(bi->fb_height);
	say(" stride ");
	sayu(bi->fb_stride);
	say(" fmt ");
	sayu(in->PixelFormat);
	say("\n     fb ");
	sayx(bi->fb_base);
	say(" size ");
	sayx(bi->fb_size);
	say("\n");
	if (bi->fb_format != ZAP_FB_NONE && bi->fb_base != 0 &&
	    (uint64_t)bi->fb_stride * bi->fb_height * 4 <= bi->fb_size) {
		bi->flags |= ZAP_BI_FB_VALID;
	} else {
		say("GOP: framebuffer not usable (Blt-only or inconsistent); HDMI console off\n");
	}
}

/* failure after the start: with ZAP_FAIL_RESET and an open log, record and warm-reset (a blind
 * run then comes back to Linux, which reads the log); otherwise wait and return to GRUB
 */
static void fail_exit(volatile struct zap_rl_hdr *lg, unsigned int wait_ms)
{
	if (ZAP_FAIL_RESET && lg != 0 && ST->RuntimeServices != NULL) {
		say("zap-efi: warm reset in 5 s (any key: return to GRUB instead)\n");
		if (wait_key(5000) == 0) {
			zap_rl_put(lg, ZAP_RL_LOADER_RESET, 0xff, EfiResetWarm);
			ST->RuntimeServices->ResetSystem(EfiResetWarm, EFI_LOAD_ERROR, 0, NULL);
		}
		return;
	}
	say("Returning to GRUB (any key: now).\n");
	wait_key(wait_ms);
}

EFI_STATUS efi_main(EFI_HANDLE image, EFI_SYSTEM_TABLE *st)
{
	const uint64_t t0 = cntvct();
	const uint64_t base = ZAP_LOAD_ADDR, size = ZAP_REGION_SIZE;
	const uint64_t psize = (uint64_t)(zap_payload_end - zap_payload_start);
	struct zap_bootinfo bi;
	EFI_PHYSICAL_ADDRESS addr = base;
	EFI_STATUS s;
	UINTN key, dsize;
	int n;

	ST = st;
	BS = st->BootServices;
	memset(&bi, 0, sizeof(bi));
	bi.magic = ZAP_BOOTINFO_MAGIC;
	bi.version = ZAP_BOOTINFO_VERSION;
	bi.size = sizeof(bi);
	bi.flags = ZAP_BI_EFI_BOOT;
	bi.cntfrq = cntfrq();
	bi.cnt_entry = t0;
	bi.mpidr = mpidr();
	bi.current_el = current_el();
	bi.region_base = base;
	bi.region_size = size;
	bi.payload_size = psize;
	bi.efi_systab = (uint64_t)(uintptr_t)st;
	bi.fw_revision = st->FirmwareRevision;
	copy_vendor(&bi);

	say("\nzap-efi " ZAP_BUILD_TAG ": Zephyr loader for the VENTUNO Q application cores\n");
	say("  EL");
	sayu(bi.current_el);
	say(" MPIDR ");
	sayx(bi.mpidr);
	say(" CNTFRQ ");
	sayu(bi.cntfrq);
	say(" fw ");
	say(bi.fw_vendor);
	say("\n  payload ");
	sayu(psize);
	say(" B -> ");
	sayx(base);
	say(" (region ");
	sayu(size >> 20);
	say(" MiB, bootinfo ");
	sayx(ZAP_BOOTINFO_ADDR);
	say(", entry ");
	sayx(ZAP_ENTRY);
	say(")\n");

	if (psize == 0 || psize > ZAP_BOOTINFO_ADDR - base || ZAP_BOOTINFO_ADDR + 4096 > base + size) {
		say("zap-efi: payload does not fit the region layout; not loading\n");
		return EFI_LOAD_ERROR;
	}

	/* RAM log first, so every later step leaves a trace */
	volatile struct zap_rl_hdr *lg = 0;

	if (ZAP_LOG_SIZE) {
		EFI_PHYSICAL_ADDRESS la = ZAP_LOG_ADDR;

		s = BS->AllocatePages(AllocateAddress, EfiLoaderData, ZAP_LOG_SIZE / 4096, &la);
		if (s == EFI_SUCCESS && la == ZAP_LOG_ADDR) {
			lg = (volatile struct zap_rl_hdr *)(uintptr_t)ZAP_LOG_ADDR;
			bi.log_boot = zap_rl_open(lg, ZAP_LOG_ADDR, ZAP_LOG_SIZE, bi.cntfrq);
			bi.log_base = ZAP_LOG_ADDR;
			bi.log_size = ZAP_LOG_SIZE;
			bi.flags |= ZAP_BI_LOG_OK;
			zap_rl_put(lg, ZAP_RL_LOADER_ENTRY, 0xff, (bi.current_el << 32) | (bi.mpidr & 0xffffffffu));
			say("  RAM log ");
			sayx(ZAP_LOG_ADDR);
			say(" run ");
			sayu(bi.log_boot);
			say("\n");
		} else {
			say("zap-efi: RAM log region in use (status ");
			sayx(s);
			say("); running without the log\n");
		}
	}

	read_gop(&bi);
	zap_rl_put(lg, ZAP_RL_LOADER_GOP, 0xff, (bi.flags & ZAP_BI_FB_VALID) ? bi.fb_base : 0);

	s = BS->AllocatePages(AllocateAddress, EfiLoaderData, size / 4096, &addr);
	if (s != EFI_SUCCESS || addr != base) {
		zap_rl_put(lg, ZAP_RL_LOADER_REGION_FAIL, 0xff, s);
		say("zap-efi: cannot reserve the Zephyr region (status ");
		sayx(s);
		say("); nothing was written.\n");
		explain_region(base, size);
		fail_exit(lg, 30000);
		return EFI_LOAD_ERROR;
	}
	zap_rl_put(lg, ZAP_RL_LOADER_REGION_OK, 0xff, base);

	say("Starting Zephyr in 3 s. Press q to return to GRUB, any other key to start now.\n");
	CHAR16 k = wait_key(3000);

	if (k == 'q' || k == 'Q') {
		zap_rl_put(lg, ZAP_RL_LOADER_ABORT, 0xff, 0);
		BS->FreePages(base, size / 4096);
		say("zap-efi: aborted, back to GRUB\n");
		return EFI_ABORTED;
	}

	memcpy((void *)(uintptr_t)base, zap_payload_start, psize);
	struct zap_bootinfo *dst = (struct zap_bootinfo *)(uintptr_t)ZAP_BOOTINFO_ADDR;

	memset(dst, 0, 4096);
	say("zap-efi: ExitBootServices and jump\n");

	/* no console output from here on: any allocation would invalidate the map key (the log
	 * writes touch only already-reserved memory)
	 */
	for (int tries = 0; tries < 4; tries++) {
		n = get_mmap(&key, &dsize);
		if (n < 0) {
			continue;
		}
		s = BS->ExitBootServices(image, key);
		if (s == EFI_SUCCESS) {
			bi.flags |= ZAP_BI_EBS_DONE;
			break;
		}
	}
	if (!(bi.flags & ZAP_BI_EBS_DONE)) {
		/* boot services are still usable: report and leave */
		zap_rl_put(lg, ZAP_RL_LOADER_EBS_FAIL, 0xff, s);
		say("zap-efi: ExitBootServices failed\n");
		BS->FreePages(base, size / 4096);
		fail_exit(lg, 5000);
		return EFI_LOAD_ERROR;
	}
	bi.cnt_ebs = cntvct();
	bi.mmap_entries = (uint32_t)n;
	zap_rl_put(lg, ZAP_RL_LOADER_EBS_OK, 0xff, (uint64_t)n);
	for (int i = 0; i < n; i++) {
		EFI_MEMORY_DESCRIPTOR *d = (EFI_MEMORY_DESCRIPTOR *)(mmap_buf + i * dsize);

		if (d->Type == EfiConventionalMemory) {
			bi.ram_conventional_pages += d->NumberOfPages;
		}
	}
	if (bi.fb_format != ZAP_FB_MASK) {
		progress_square(&bi, 0, 0xff2020); /* red: loader done, jumping */
	}
	zap_rl_put(lg, ZAP_RL_LOADER_JUMP, 0xff, ZAP_ENTRY);
	bi.cnt_jump = cntvct();
	memcpy(dst, &bi, sizeof(bi));
	zap_jump(ZAP_ENTRY, base, size, lg ? ZAP_LOG_ADDR : 0, lg ? ZAP_LOG_SIZE : 0);
}

/* raw arm64 Image boot (QEMU -kernel, booti): MMU and D-cache off, called on a private stack */
void raw_main(void)
{
	struct zap_bootinfo *dst = (struct zap_bootinfo *)(uintptr_t)ZAP_BOOTINFO_ADDR;
	const uint64_t psize = (uint64_t)(zap_payload_end - zap_payload_start);

	memcpy((void *)(uintptr_t)ZAP_LOAD_ADDR, zap_payload_start, psize);
	memset(dst, 0, 4096);
	dst->magic = ZAP_BOOTINFO_MAGIC;
	dst->version = ZAP_BOOTINFO_VERSION;
	dst->size = sizeof(*dst);
	dst->flags = ZAP_BI_RAW_BOOT;
	dst->cntfrq = cntfrq();
	dst->cnt_entry = dst->cnt_jump = cntvct();
	dst->mpidr = mpidr();
	dst->current_el = current_el();
	dst->region_base = ZAP_LOAD_ADDR;
	dst->region_size = ZAP_REGION_SIZE;
	dst->payload_size = psize;
	zap_jump(ZAP_ENTRY, ZAP_LOAD_ADDR, ZAP_REGION_SIZE, 0, 0);
}
