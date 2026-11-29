/* VENTUNO Q Zephyr loader: file image == memory image, linked at 0 (all code PC-relative).
 * SPDX-License-Identifier: Apache-2.0 */
OUTPUT_ARCH(aarch64)
ENTRY(_head)
SECTIONS
{
	. = 0;
	.head : { KEEP(*(.head)) }
	. = ALIGN(4096);
	_text_start = .;
	.text : {
		*(.text .text.*)
		*(.rodata .rodata.*)
		. = ALIGN(16);
		KEEP(*(.payload))
	}
	. = ALIGN(4096);
	_text_end = .;
	_data_start = .;
	.data : {
		*(.data .data.*)
		*(.bss .bss.*)
		*(COMMON)
		/* keep the section non-empty and its file size page aligned */
		. = ALIGN(4096);
	}
	_data_end = .;
	_end = .;
	_text_size = _text_end - _text_start;
	_data_size = _data_end - _data_start;
	_image_size = _end;
	/DISCARD/ : { *(.comment) *(.note .note.*) *(.eh_frame .eh_frame_hdr) *(.dynamic) *(.dynsym)
		      *(.dynstr) *(.hash) *(.gnu.hash) *(.interp) }
}
