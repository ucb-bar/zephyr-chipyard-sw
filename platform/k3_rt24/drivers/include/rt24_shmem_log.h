/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RT24_SHMEM_LOG_H_
#define RT24_SHMEM_LOG_H_
#include <stdint.h>

/* Layout of the spacemit,rt24-log region (0x1_00df_d000 on rcpu1). A reader
 * (debugger, or Linux once a mapping is agreed) takes `wr` modulo `size` as
 * the next write position; bytes [wr - size, wr) are valid once wr >= size. */
#define RT24_LOG_MAGIC 0x474c5452u /* "RTLG" */

struct rt24_log_hdr {
	uint32_t magic;
	uint32_t size; /* bytes in buf[] */
	uint32_t wr;   /* total bytes written (wraps at 2^32) */
	uint32_t boots;
	char buf[];
};
#endif
