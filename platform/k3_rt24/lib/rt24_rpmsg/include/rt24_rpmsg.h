/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RT24_RPMSG_H_
#define RT24_RPMSG_H_

#include <openamp/open_amp.h>
#include <openamp/remoteproc.h>

#define RT24_VRING_COUNT 2
#define RT24_VDEV_NOTIFYID 0xff /* not used for kicks; vrings carry 0 and 1 */

/* Resource table layout, compatible with what the flash ESOS publishes
 * (ESOS bsp/spacemit/drivers/rproc/spacemit_rproc.h) and with the Linux
 * remoteproc core: one rpmsg vdev with two vrings, Linux picks the vring and
 * buffer addresses from its carve-outs. */
struct rt24_rsc_table {
	struct resource_table hdr;
	uint32_t offset[2];
	struct fw_rsc_vdev vdev;
	struct fw_rsc_vdev_vring vring0;
	struct fw_rsc_vdev_vring vring1;
	struct fw_rsc_trace trace;
} METAL_PACKED_END;

extern struct rt24_rsc_table rt24_rsc_table;

/* Bring up the rpmsg device side. Blocks until Linux (or the loopback host)
 * sets DRIVER_OK in the vdev status. ns_cb may be NULL. */
struct rpmsg_device *rt24_rpmsg_init(rpmsg_ns_bind_cb ns_cb);

/* Clear before rt24_rpmsg_init() if the timer interrupt is known not to work;
 * the DRIVER_OK wait then polls on mcycle instead of sleeping. */
extern volatile bool rt24_rpmsg_timer_ok;

/* Called from the doorbell path; wakes the notification thread. */
void rt24_rpmsg_kicked(void);

/* Without a zephyr,ipc mailbox the application must provide this. */
int rt24_rpmsg_backend_notify(uint32_t notifyid);

#endif
