/* RISC-V Image header first in the image (ROM_START, rom_start is ALIGN(16)
 * at ROM_BASE = the zephyr,sram base for this non-XIP target). */
KEEP(*(.k3ap_image_header))
