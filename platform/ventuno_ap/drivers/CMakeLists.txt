# SPDX-License-Identifier: Apache-2.0
zephyr_library_named(ventuno_ap_drivers)
zephyr_library_sources_ifdef(CONFIG_UART_QCOM_GENI_POLL serial/uart_qcom_geni_poll.c)
zephyr_library_sources_ifdef(CONFIG_ZAP_CONSOLE console/zap_console.c)
# the console renders with Zephyr's own CFB fonts (subsys/fb/cfb_fonts.c, Apache-2.0)
zephyr_library_include_directories_ifdef(CONFIG_ZAP_CONSOLE ${ZEPHYR_BASE}/subsys/fb)
