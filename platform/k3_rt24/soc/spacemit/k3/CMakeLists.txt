# SPDX-License-Identifier: Apache-2.0
zephyr_include_directories(.)
set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/riscv/common/linker.ld CACHE INTERNAL "")
# Place .resource_table in the rcpu1_rsc_table carve-out (DT region RSC_TABLE).
zephyr_linker_sources_ifdef(CONFIG_K3_RT24_RSC_TABLE SECTIONS rsc_table.ld)
zephyr_sources_ifdef(CONFIG_K3_RT24_SPL_SYNC soc.c)
zephyr_sources_ifdef(CONFIG_ARCH_CACHE cache.c)
