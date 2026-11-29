/*
 * rpmsg device side for RT24 #1, attached to by the Linux k3-rproc driver.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Flow (mirrors what the flash ESOS does, reimplemented on the Zephyr OpenAMP
 * module; ESOS bsp/spacemit/drivers/rproc/spacemit-rproc.c):
 *  1. the resource table sits at the rcpu1_rsc_table carve-out;
 *  2. Linux attaches, allocates vrings (vdev0vring0/1, on-chip SRAM) and
 *     buffers (vdev0buffer, DDR), writes their addresses and DRIVER_OK into
 *     the table, and copies its table to the carve-out on every kick
 *     (k3-rproc.c spacemit_rproc_kick, memcpy_toio);
 *  3. we wait for DRIVER_OK, map the vrings at the addresses Linux chose
 *     (identity: the RT24 sees physical addresses, no MMU in use), and
 *     announce endpoints by name service;
 *  4. doorbells: Linux kicks vq<n> on mailbox4 channel n; we notify id n on
 *     channel n (ESOS spacemit_proc_notify).
 */
#include <zephyr/kernel.h>
#include <zephyr/arch/riscv/csr.h>
#include <zephyr/cache.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <metal/sys.h>
#include <metal/io.h>
#include <rt24_rpmsg.h>

#if DT_HAS_CHOSEN(zephyr_ipc)
#include <zephyr/drivers/mbox.h>
#define RT24_HAS_MBOX 1
static const struct device *const mbox_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_ipc));
#endif

LOG_MODULE_REGISTER(rt24_rpmsg, LOG_LEVEL_INF);

#define SHM_NODE  DT_CHOSEN(zephyr_ipc_shm)
#define SHM_BASE  DT_REG_ADDR(SHM_NODE)
#define SHM_SIZE  DT_REG_SIZE(SHM_NODE)

static metal_phys_addr_t shm_phys = SHM_BASE;
static metal_phys_addr_t rsc_phys;
static struct metal_io_region shm_io;
static struct metal_io_region rsc_io;
static struct rpmsg_virtio_device rvdev;
static struct virtio_device *vdev;

static K_SEM_DEFINE(kick_sem, 0, 1);
static K_THREAD_STACK_DEFINE(notify_stack, 2048);
volatile bool rt24_rpmsg_timer_ok = true;
static struct k_thread notify_thread;

void rt24_rpmsg_kicked(void)
{
	k_sem_give(&kick_sem);
}

#ifdef RT24_HAS_MBOX
static void mbox_cb(const struct device *dev, mbox_channel_id_t ch, void *user, struct mbox_msg *m)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ch);
	ARG_UNUSED(user);
	ARG_UNUSED(m);
	rt24_rpmsg_kicked();
}

int rt24_rpmsg_backend_notify(uint32_t notifyid)
{
	int ret;

	/* the FIFO only holds doorbells; a full FIFO already wakes the host */
	ret = mbox_send(mbox_dev, notifyid, NULL);
	return ret == -EBUSY ? 0 : ret;
}
#endif

static int notify(void *priv, uint32_t id)
{
	ARG_UNUSED(priv);
	return rt24_rpmsg_backend_notify(id);
}

static void notify_loop(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	for (;;) {
		k_sem_take(&kick_sem, K_FOREVER);
		rproc_virtio_notified(vdev, RSC_NOTIFY_ID_ANY);
	}
}

struct rpmsg_device *rt24_rpmsg_init(rpmsg_ns_bind_cb ns_cb)
{
	struct metal_init_params params = METAL_INIT_DEFAULTS;
	struct fw_rsc_vdev_vring *vr[RT24_VRING_COUNT] = {&rt24_rsc_table.vring0,
							  &rt24_rsc_table.vring1};
	int ret;

	ret = metal_init(&params);
	if (ret) {
		LOG_ERR("metal_init %d", ret);
		return NULL;
	}

	metal_io_init(&shm_io, (void *)SHM_BASE, &shm_phys, SHM_SIZE, -1, 0, NULL);
	rsc_phys = (uintptr_t)&rt24_rsc_table;
	metal_io_init(&rsc_io, &rt24_rsc_table, &rsc_phys, sizeof(rt24_rsc_table), -1, 0, NULL);

#ifdef RT24_HAS_MBOX
	if (!device_is_ready(mbox_dev)) {
		LOG_ERR("mailbox not ready");
		return NULL;
	}
	for (uint32_t ch = 0; ch < RT24_VRING_COUNT; ch++) {
		mbox_register_callback(mbox_dev, ch, mbox_cb, NULL);
		mbox_set_enabled(mbox_dev, ch, true);
	}
#endif

	vdev = rproc_virtio_create_vdev(VIRTIO_DEV_DEVICE, RT24_VDEV_NOTIFYID,
					&rt24_rsc_table.vdev, &rsc_io, NULL, notify, NULL);
	if (vdev == NULL) {
		LOG_ERR("create vdev");
		return NULL;
	}

	/* rproc_virtio_wait_remote_ready() spins without yielding; sleep instead
	 * so lower-priority RT24 threads keep running while Linux is absent. */
	LOG_INF("waiting for the host (DRIVER_OK)");
	/* Linux writes the table from the AP (memcpy_toio on each kick): drop our
	 * cached copy before every look at the status byte */
	while (sys_cache_data_invd_range(&rt24_rsc_table, sizeof(rt24_rsc_table)),
	       !(*(volatile uint8_t *)&rt24_rsc_table.vdev.status &
		 VIRTIO_CONFIG_STATUS_DRIVER_OK)) {
		if (rt24_rpmsg_timer_ok) {
			k_msleep(1);
		} else {
			/* no timer interrupt: poll at ~1 ms of core cycles */
			uint64_t c0 = csr_read(mcycle);

			while (csr_read(mcycle) - c0 < 600000u) {
			}
		}
	}

	for (int i = 0; i < RT24_VRING_COUNT; i++) {
		LOG_INF("vring%d da 0x%08x num %u align %u notifyid %u", i, vr[i]->da, vr[i]->num,
			vr[i]->align, vr[i]->notifyid);
		ret = rproc_virtio_init_vring(vdev, i, vr[i]->notifyid,
					      (void *)(uintptr_t)vr[i]->da, &rsc_io, vr[i]->num,
					      vr[i]->align);
		if (ret) {
			LOG_ERR("vring%d init %d", i, ret);
			goto fail;
		}
	}

	ret = rpmsg_init_vdev(&rvdev, vdev, ns_cb, &shm_io, NULL);
	if (ret) {
		LOG_ERR("rpmsg_init_vdev %d", ret);
		goto fail;
	}

	k_thread_create(&notify_thread, notify_stack, K_THREAD_STACK_SIZEOF(notify_stack),
			notify_loop, NULL, NULL, NULL, CONFIG_K3_RT24_RPMSG_THREAD_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&notify_thread, "rt24_rpmsg");

	return rpmsg_virtio_get_rpmsg_device(&rvdev);

fail:
	rproc_virtio_remove_vdev(vdev);
	return NULL;
}
