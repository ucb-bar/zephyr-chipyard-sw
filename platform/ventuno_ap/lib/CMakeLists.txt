# SPDX-License-Identifier: Apache-2.0
if(CONFIG_ZAP_RAMLOG)
  zephyr_library_named(ventuno_ap_ramlog)
  zephyr_library_sources(zap_ramlog.c)
endif()
