# SPDX-License-Identifier: Apache-2.0
zephyr_library_named(k3_ap_drivers)
zephyr_library_sources_ifdef(CONFIG_K3AP_SBI_CONSOLE console/k3ap_sbi_console.c)
if(CONFIG_K3AP_TIMER)
  zephyr_library_include_directories(${ZEPHYR_BASE}/drivers/timer)
  zephyr_library_sources(timer/k3ap_timer.c)
endif()
# Same polling PXA UART driver as the RT24 target (one source of truth).
zephyr_library_sources_ifdef(CONFIG_UART_SPACEMIT_PXA
  ${CMAKE_CURRENT_LIST_DIR}/../../k3_rt24/drivers/serial/uart_spacemit_pxa.c)
