/*
 * VENTUNO Q console (framebuffer + UART) extras.
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZAP_CONSOLE_H
#define ZAP_CONSOLE_H

#include <stdbool.h>
#include "zap_bootinfo.h"

/* boot info left by the EFI loader, or NULL if the magic does not match (QEMU -kernel ELF) */
const struct zap_bootinfo *zap_bootinfo_get(void);

/* true if text goes to the framebuffer */
bool zap_console_fb_active(void);

/* overwrite the fixed status line at the bottom of the screen (framebuffer only; no scroll) */
void zap_console_status(const char *s);

#endif
