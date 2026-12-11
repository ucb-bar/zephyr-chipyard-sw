/*
 * rpmsg echo service on RT24 #1.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Announces "rpmsg-raw" by name service, so the Linux rpmsg_char driver
 * (CONFIG_RPMSG_CHAR=y on the board kernel) creates /dev/rpmsgN for it; every
 * message is sent back unchanged.
 */
#include <zephyr/kernel.h>
#include <rt24_rpmsg.h>

#define ECHO_SERVICE "rpmsg-raw"

static struct rpmsg_endpoint ept;
static atomic_t n_echo;

static int echo_cb(struct rpmsg_endpoint *e, void *data, size_t len, uint32_t src, void *priv)
{
	ARG_UNUSED(priv);
	atomic_inc(&n_echo);
	return rpmsg_sendto(e, data, len, src) < 0 ? RPMSG_ERR_NO_BUFF : RPMSG_SUCCESS;
}

int main(void)
{
	struct rpmsg_device *rdev;
	int ret;

	printk("rpmsg_echo: %s, resource table @%p\n", CONFIG_BOARD_TARGET, &rt24_rsc_table);
	rdev = rt24_rpmsg_init(NULL);
	if (rdev == NULL) {
		printk("rpmsg_echo: init failed\n");
		return 0;
	}
	ret = rpmsg_create_ept(&ept, rdev, ECHO_SERVICE, RPMSG_ADDR_ANY, RPMSG_ADDR_ANY, echo_cb,
			       NULL);
	printk("rpmsg_echo: endpoint '%s' addr 0x%x (%d), announced\n", ECHO_SERVICE, ept.addr,
	       ret);
	for (;;) {
		k_sleep(K_SECONDS(10));
		printk("rpmsg_echo: %ld messages echoed\n", (long)atomic_get(&n_echo));
	}
	return 0;
}
