# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ventuno_xs_periodic)

# xs_os.h: ModelBlaster's portable OS layer (runtime/modelblaster_pool/xs_os.h). Use a copy with
# the C454 fix (xs_os_sleep_until maps the raw counter onto the kernel tick timeline), e.g.
# /scratch2/dima/k3_rt24/esos_build/xs_os_fix. With the unfixed header every release sleeps an
# extra "counter value at Zephyr start" (seconds on this board: the counter runs from SoC reset).
set(XS_OS_DIR "" CACHE PATH "directory containing xs_os.h")
if(NOT EXISTS "${XS_OS_DIR}/xs_os.h")
  message(FATAL_ERROR "pass -DXS_OS_DIR=<dir with xs_os.h> (C454-fixed copy)")
endif()
set(PERIOD_US 1000 CACHE STRING "release period")
set(N_ITER 20000 CACHE STRING "releases per CPU")
target_include_directories(app PRIVATE ${XS_OS_DIR})
target_compile_definitions(app PRIVATE PERIOD_US=${PERIOD_US} N_ITER=${N_ITER})
target_sources(app PRIVATE src/main.c)
