# SPDX-License-Identifier: Apache-2.0
zephyr_include_directories(.)
set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/riscv/common/linker.ld CACHE INTERNAL "")
zephyr_linker_sources(ROM_START SORT_KEY 0x0_k3ap_header image_header.ld)
zephyr_sources(entry.S soc.c)
