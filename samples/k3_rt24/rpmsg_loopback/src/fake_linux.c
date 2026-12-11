/*
 * In-image stand-in for the Linux rpmsg host, for the Spike loopback test.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <string.h>
#include <stdio.h>
#include <metal/io.h>
#include <rt24_rpmsg.h>

#define SHM_BASE DT_REG_ADDR(DT_CHOSEN(zephyr_ipc_shm))
#define SHM_SIZE DT_REG_SIZE(DT_CHOSEN(zephyr_ipc_shm))
#define VRING0_DA DT_REG_ADDR(DT_NODELABEL(vring0))
#define VRING1_DA DT_REG_ADDR(DT_NODELABEL(vring1))
#define N_MSG 16

static struct metal_io_region h_shm_io, h_rsc_io;
static metal_phys_addr_t h_shm_phys = SHM_BASE, h_rsc_phys;
static struct rpmsg_virtio_device h_rvdev;
static struct rpmsg_virtio_shm_pool h_pool;
static struct virtio_device *h_vdev;
static struct rpmsg_endpoint h_ept;
static K_SEM_DEFINE(h_kick, 0, 1);
static K_SEM_DEFINE(h_ns, 0, 1);
static K_SEM_DEFINE(h_rx, 0, 1);
static uint32_t ns_dest;
static char ns_name[RPMSG_NAME_SIZE];
static char rx_buf[64];
static size_t rx_len;

/* device -> host doorbell (rt24_rpmsg uses this when there is no mailbox) */
int rt24_rpmsg_backend_notify(uint32_t notifyid)
{
	ARG_UNUSED(notifyid);
	k_sem_give(&h_kick);
	return 0;
}

/* host -> device doorbell */
static int h_notify(void *priv, uint32_t id)
{
	ARG_UNUSED(priv);
	ARG_UNUSED(id);
	rt24_rpmsg_kicked();
	return 0;
}

static void h_ns_bind(struct rpmsg_device *rdev, const char *name, uint32_t dest)
{
	ARG_UNUSED(rdev);
	strncpy(ns_name, name, sizeof(ns_name) - 1);
	ns_dest = dest;
	k_sem_give(&h_ns);
}

static int h_rx_cb(struct rpmsg_endpoint *e, void *data, size_t len, uint32_t src, void *priv)
{
	rx_len = MIN(len, sizeof(rx_buf));
	memcpy(rx_buf, data, rx_len);
	k_sem_give(&h_rx);
	return RPMSG_SUCCESS;
}

static void h_poll(void *a, void *b, void *c)
{
	for (;;) {
		k_sem_take(&h_kick, K_FOREVER);
		rproc_virtio_notified(h_vdev, RSC_NOTIFY_ID_ANY);
	}
}
K_THREAD_STACK_DEFINE(h_poll_stack, 2048);
static struct k_thread h_poll_thread;

static void fake_linux(void *a, void *b, void *c)
{
	struct fw_rsc_vdev_vring *vr[2] = {&rt24_rsc_table.vring0, &rt24_rsc_table.vring1};
	uint32_t da[2] = {VRING0_DA, VRING1_DA};
	int ret, ok = 0;

	k_msleep(50); /* let main() reach the DRIVER_OK wait first */
	printk("fake_linux: allocating vrings at 0x%x/0x%x, buffers at 0x%llx\n", da[0], da[1],
	       (unsigned long long)SHM_BASE);
	for (int i = 0; i < 2; i++) {
		vr[i]->da = da[i];
		memset((void *)(uintptr_t)da[i], 0, 0x3000);
	}
	h_rsc_phys = (uintptr_t)&rt24_rsc_table;
	metal_io_init(&h_rsc_io, &rt24_rsc_table, &h_rsc_phys, sizeof(rt24_rsc_table), -1, 0,
		      NULL);
	metal_io_init(&h_shm_io, (void *)SHM_BASE, &h_shm_phys, SHM_SIZE, -1, 0, NULL);

	h_vdev = rproc_virtio_create_vdev(VIRTIO_DEV_DRIVER, RT24_VDEV_NOTIFYID,
					  &rt24_rsc_table.vdev, &h_rsc_io, NULL, h_notify, NULL);
	for (int i = 0; i < 2; i++) {
		ret = rproc_virtio_init_vring(h_vdev, i, vr[i]->notifyid, (void *)(uintptr_t)da[i],
					      &h_rsc_io, vr[i]->num, vr[i]->align);
		if (ret) {
			printk("fake_linux: vring%d %d\n", i, ret);
			return;
		}
	}
	rpmsg_virtio_init_shm_pool(&h_pool, (void *)SHM_BASE, SHM_SIZE);
	k_thread_create(&h_poll_thread, h_poll_stack, K_THREAD_STACK_SIZEOF(h_poll_stack), h_poll,
			NULL, NULL, NULL, 4, 0, K_NO_WAIT);
	ret = rpmsg_init_vdev(&h_rvdev, h_vdev, h_ns_bind, &h_shm_io, &h_pool);
	printk("fake_linux: host online (%d), status 0x%x\n", ret, rt24_rsc_table.vdev.status);

	if (k_sem_take(&h_ns, K_SECONDS(5))) {
		printk("fake_linux: FAIL no name-service announcement\n");
		return;
	}
	printk("fake_linux: NS announcement '%s' at 0x%x\n", ns_name, ns_dest);
	ret = rpmsg_create_ept(&h_ept, rpmsg_virtio_get_rpmsg_device(&h_rvdev), ns_name,
			       RPMSG_ADDR_ANY, ns_dest, h_rx_cb, NULL);
	for (int i = 0; i < N_MSG; i++) {
		char msg[32];
		int n = snprintf(msg, sizeof(msg), "ping %d", i);

		ret = rpmsg_send(&h_ept, msg, n);
		if (ret < 0 || k_sem_take(&h_rx, K_SECONDS(2))) {
			printk("fake_linux: FAIL msg %d (send %d)\n", i, ret);
			break;
		}
		ok += (rx_len == (size_t)n && memcmp(rx_buf, msg, n) == 0);
	}
	printk("fake_linux: %s %d/%d echoes matched\n", ok == N_MSG ? "PASS" : "FAIL", ok, N_MSG);
}

K_THREAD_DEFINE(fake_linux_tid, 4096, fake_linux, NULL, NULL, NULL, 3, 0, 0);
