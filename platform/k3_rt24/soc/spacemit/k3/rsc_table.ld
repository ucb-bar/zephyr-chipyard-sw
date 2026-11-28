/* SPDX-License-Identifier: Apache-2.0 */
/* The Linux k3-rproc driver reads the resource table from the rcpu1_rsc_table
 * reserved-memory region (attach) or from the ELF .resource_table section
 * (load); keep it at the start of that region either way. */
SECTION_PROLOGUE(.resource_table,,)
{
	. = ALIGN(8);
	KEEP(*(.resource_table*))
} > RSC_TABLE
