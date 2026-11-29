# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(k3_ap_vec_ime)

# ModelBlaster's A100 IME GEMM kernel, used unmodified:
#   kernels/ime_k3_a100/ime_k3_a100_matmul_s8_ime_vmadot_8x16x8.c
#   (added in ModelBlaster e65c5cf4; identical in the zephyr-chipyard-sw pin
#   682ef2ae and on k3-kernopt8 cfb1867e, sha256 98a58360...f032)
set(MB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../modelblaster" CACHE PATH "ModelBlaster checkout")
set(MB_GEMM "${MB_DIR}/kernels/ime_k3_a100/ime_k3_a100_matmul_s8_ime_vmadot_8x16x8.c")
if(NOT EXISTS "${MB_GEMM}")
  message(FATAL_ERROR "ModelBlaster GEMM kernel not found: ${MB_GEMM}; pass -DMB_DIR=<ModelBlaster>")
endif()

target_sources(app PRIVATE src/main.c src/vec_part.c)
target_compile_definitions(app PRIVATE MB_GEMM_FILE="${MB_GEMM}")
option(VEC_ASSUME_IME "run IME steps without the SpacemiT mvendorid check (Spike + spike_ime)" OFF)
if(VEC_ASSUME_IME)
  target_compile_definitions(app PRIVATE VEC_ASSUME_IME)
endif()
# Vector code only in these files: the kernel itself is built without V
# (Zephyr has no vector context; see platform/k3_ap/include/k3ap.h).
set_source_files_properties(src/vec_part.c PROPERTIES COMPILE_OPTIONS
  "-march=rv64imafdcv_zicsr_zifencei_zba_zbb_zbs;-O2")
