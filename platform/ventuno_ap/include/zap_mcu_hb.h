/*
 * MCU board-watchdog heartbeat on GPIO_42 and stage codes (lib/zap_mcu_hb.c).
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef ZAP_MCU_HB_H
#define ZAP_MCU_HB_H
#include <stdint.h>
#ifdef CONFIG_ZAP_MCU_HEARTBEAT
void zap_mcu_stage(int n);      /* queue stage code n (2..15), sent by the heartbeat timer */
void zap_mcu_stage_sync(int n); /* send now by busy-waiting (reset / fatal paths) */
void zap_mcu_on_log(uint16_t stage, uint64_t arg); /* RAM-log hook: maps log stages to codes */
#else
static inline void zap_mcu_stage(int n) { (void)n; }
static inline void zap_mcu_stage_sync(int n) { (void)n; }
static inline void zap_mcu_on_log(uint16_t stage, uint64_t arg) { (void)stage; (void)arg; }
#endif
#endif
