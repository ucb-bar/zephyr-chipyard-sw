# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(k3_rt24_xs_periodic)

# xs_os.h is ModelBlaster's portable OS layer (runtime/modelblaster_pool/xs_os.h,
# added on ModelBlaster k3-models-xpurt, 2026-11-26). The ModelBlaster pin of the
# XPURT branch predates it, so the directory is configurable.
set(XS_OS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../modelblaster/runtime/modelblaster_pool"
    CACHE PATH "directory containing xs_os.h")
if(NOT EXISTS "${XS_OS_DIR}/xs_os.h")
  message(FATAL_ERROR "xs_os.h not found in XS_OS_DIR=${XS_OS_DIR}; pass "
          "-DXS_OS_DIR=<ModelBlaster>/runtime/modelblaster_pool (ModelBlaster 51e4f1bc or later)")
endif()
target_include_directories(app PRIVATE ${XS_OS_DIR})
target_sources(app PRIVATE src/main.c)
