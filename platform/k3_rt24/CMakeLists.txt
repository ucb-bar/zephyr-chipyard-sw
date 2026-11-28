# SPDX-License-Identifier: Apache-2.0
add_subdirectory(drivers)
add_subdirectory_ifdef(CONFIG_K3_RT24_RPMSG lib/rt24_rpmsg)
