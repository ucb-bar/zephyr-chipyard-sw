/*
 * Zephyr-side API of the boot-stage RAM log (lib/zap_ramlog.c, format in zap_ramlog.h).
 * Test-value ids (zap_log_val): 0x01xx hello_all, 0x02xx smp_test, 0x03xx neon_smoke,
 * 0x04xx xs_periodic; the low byte is usually a CPU number (see scripts/zap_ramlog_read.py).
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZAP_LOG_H
#define ZAP_LOG_H

#include <stdint.h>
#include <stdbool.h>
#include "zap_ramlog.h"

#ifdef CONFIG_ZAP_RAMLOG
void zap_log(uint16_t stage, uint64_t arg);
/* ZAP_RL_TEST record: id << 48 | value (value truncated to 48 bits) */
void zap_log_val(uint16_t id, uint64_t value);
/* log the result, then (CONFIG_ZAP_RESET_WHEN_DONE) wait and warm-reset; returns if no reset */
void zap_finish(int app, bool pass);
#else
static inline void zap_log(uint16_t stage, uint64_t arg) { (void)stage; (void)arg; }
static inline void zap_log_val(uint16_t id, uint64_t value) { (void)id; (void)value; }
static inline void zap_finish(int app, bool pass) { (void)app; (void)pass; }
#endif

#endif
