# SPDX-License-Identifier: Apache-2.0
zephyr_include_directories(include)
zephyr_library_named(k3_rt24_rpmsg)
zephyr_library_sources(rt24_rsc_table.c rt24_rpmsg.c)
