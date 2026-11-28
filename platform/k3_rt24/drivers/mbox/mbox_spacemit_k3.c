/*
 * SpacemiT K3 mailbox, Zephyr MBOX driver (RT24 side).
 * SPDX-License-Identifier: Apache-2.0
 */
#define DT_DRV_COMPAT spacemit_k3_mailbox

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/irq.h>
#include <zephyr/spinlock.h>
#include "k3_mbox_ll.h"

struct k3mb_config {
	uintptr_t base;
	uint32_t local_user;
	void (*irq_config)(void);
};

struct k3mb_data {
	struct k_spinlock lock;
	mbox_callback_t cb[K3MB_NUM_CHANNELS];
	void *user_data[K3MB_NUM_CHANNELS];
};

static void k3mb_isr(const struct device *dev)
{
	const struct k3mb_config *cfg = dev->config;
	struct k3mb_data *data = dev->data;
	uint32_t msgs[K3MB_NUM_CHANNELS] = {0};
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint32_t hit = k3mb_service(cfg->base, cfg->local_user, msgs);

	k_spin_unlock(&data->lock, key);

	for (uint32_t ch = 0; ch < K3MB_NUM_CHANNELS; ch++) {
		if ((hit & BIT(ch)) && data->cb[ch] != NULL) {
			struct mbox_msg m = {.data = &msgs[ch], .size = sizeof(uint32_t)};

			data->cb[ch](dev, ch, data->user_data[ch], &m);
		}
	}
}

static int k3mb_drv_send(const struct device *dev, mbox_channel_id_t ch, const struct mbox_msg *msg)
{
	const struct k3mb_config *cfg = dev->config;
	struct k3mb_data *data = dev->data;
	uint32_t word = 0;
	int ret;

	if (ch >= K3MB_NUM_CHANNELS) {
		return -EINVAL;
	}
	if (msg != NULL && msg->size > sizeof(uint32_t)) {
		return -EMSGSIZE;
	}
	if (msg != NULL && msg->data != NULL && msg->size > 0) {
		memcpy(&word, msg->data, msg->size);
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	ret = k3mb_send(cfg->base, 1u - cfg->local_user, ch, word);
	k_spin_unlock(&data->lock, key);

	return ret == 0 ? 0 : -EBUSY;
}

static int k3mb_register_callback(const struct device *dev, mbox_channel_id_t ch,
				  mbox_callback_t cb, void *user_data)
{
	struct k3mb_data *data = dev->data;

	if (ch >= K3MB_NUM_CHANNELS) {
		return -EINVAL;
	}
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->cb[ch] = cb;
	data->user_data[ch] = user_data;
	k_spin_unlock(&data->lock, key);
	return 0;
}

static int k3mb_mtu_get(const struct device *dev)
{
	ARG_UNUSED(dev);
	return sizeof(uint32_t);
}

static uint32_t k3mb_max_channels_get(const struct device *dev)
{
	ARG_UNUSED(dev);
	return K3MB_NUM_CHANNELS;
}

static int k3mb_set_enabled(const struct device *dev, mbox_channel_id_t ch, bool enabled)
{
	const struct k3mb_config *cfg = dev->config;
	struct k3mb_data *data = dev->data;

	if (ch >= K3MB_NUM_CHANNELS) {
		return -EINVAL;
	}
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	if (enabled) {
		k3mb_rx_enable(cfg->base, cfg->local_user, ch);
	} else {
		k3mb_rx_disable(cfg->base, cfg->local_user, ch);
	}
	k_spin_unlock(&data->lock, key);
	return 0;
}

static DEVICE_API(mbox, k3mb_api) = {
	.send = k3mb_drv_send,
	.register_callback = k3mb_register_callback,
	.mtu_get = k3mb_mtu_get,
	.max_channels_get = k3mb_max_channels_get,
	.set_enabled = k3mb_set_enabled,
};

static int k3mb_init(const struct device *dev)
{
	const struct k3mb_config *cfg = dev->config;

	/* No register writes here: the mailbox is shared with Linux, which may
	 * already be attached. Channels are armed by set_enabled(). */
	cfg->irq_config();
	return 0;
}

#define K3MB_INIT(n)                                                                               \
	static void k3mb_irq_config_##n(void)                                                      \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), k3mb_isr,                   \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static const struct k3mb_config k3mb_config_##n = {                                        \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.local_user = DT_INST_PROP(n, local_user),                                         \
		.irq_config = k3mb_irq_config_##n,                                                 \
	};                                                                                         \
	static struct k3mb_data k3mb_data_##n;                                                     \
	DEVICE_DT_INST_DEFINE(n, k3mb_init, NULL, &k3mb_data_##n, &k3mb_config_##n, POST_KERNEL,   \
			      CONFIG_MBOX_INIT_PRIORITY, &k3mb_api);

DT_INST_FOREACH_STATUS_OKAY(K3MB_INIT)
