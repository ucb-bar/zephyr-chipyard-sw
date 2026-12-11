# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ventuno_neon_smoke)
target_sources(app PRIVATE src/main.c src/kern_i8.c)
# Armv8.2-A + dotprod is common to the A78C and the A55 (and to QEMU's cortex-a76)
set_source_files_properties(src/kern_i8.c PROPERTIES COMPILE_OPTIONS "-O3;-march=armv8.2-a+dotprod")
