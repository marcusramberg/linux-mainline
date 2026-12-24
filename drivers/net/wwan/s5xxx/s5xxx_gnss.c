// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 GNSS receiver boot
 *
 * Copyright (c) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The modem package has a GNSS receiver, which the system uses over SPI. But it
 * is the modem that loads its firmware, from the shared memory.
 */

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/skbuff.h>

#include "s5xxx.h"

#define GNSS_REPLY_TIMEOUT_MS	2000

#define GNSS_CMD_INIT		0x0201
#define GNSS_CMD_POWER_ON	0x0202
#define GNSS_CMD_ASSERT_RESET	0x0203
#define GNSS_CMD_RELEASE_RESET	0x0204
#define GNSS_CMD_LOAD		0x0e05
#define GNSS_CMD_CONTROL	0x0e09

/* Third byte of the reply to GNSS_CMD_INIT */
#define GNSS_STATE_OFF		0
#define GNSS_STATE_RUNNING	1
#define GNSS_STATE_RESET	2

/* First argument of GNSS_CMD_CONTROL, the second is 0 if there is no name */
#define GNSS_CONTROL_START	0x00020020
#define  GNSS_CONTROL_START_ARG	0x60000001
#define GNSS_CONTROL_STOP	0x01020000
#define GNSS_CONTROL_STATUS1	0x00240000
#define GNSS_CONTROL_STATUS2	0x00230000

/* Start of the image, which is followed by its configuration */
struct s5xxx_gnss_image {
	__le32 magic;
	__le32 config_size;	/* with this member */
} __packed;

struct s5xxx_gnss_cmd {
	__le16 cmd;
	__le32 args[3];
} __packed;

/* Returns true if the driver has waited for this message */
bool s5xxx_gnss_rx(struct s5xxx_modem *sm, const struct sk_buff *skb)
{
	if (!READ_ONCE(sm->gnss_booting))
		return false;

	sm->gnss_state = skb->len > 2 ? skb->data[2] : GNSS_STATE_OFF;
	complete(&sm->gnss_reply);

	return true;
}

static int s5xxx_gnss_send(struct s5xxx_modem *sm, const void *cmd, u32 len)
{
	struct s5xxx_port *port = s5xxx_port_find(sm, S5XXX_CH_GNSS_BOOT);
	int ret;

	/* A modem that has crashed is booted again, through the same ring */
	if (READ_ONCE(sm->state) != S5XXX_STATE_ONLINE)
		return -ENODEV;

	reinit_completion(&sm->gnss_reply);

	ret = s5xxx_ring_send(&sm->rings[S5XXX_RING_RAW], S5XXX_CH_GNSS_BOOT,
			      &port->seq, S5XXX_FRAME_SINGLE, cmd, len);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&sm->gnss_reply,
					 msecs_to_jiffies(GNSS_REPLY_TIMEOUT_MS)))
		return -ETIMEDOUT;

	return 0;
}

static int s5xxx_gnss_cmd(struct s5xxx_modem *sm, u16 cmd)
{
	__le16 msg = cpu_to_le16(cmd);

	return s5xxx_gnss_send(sm, &msg, sizeof(msg));
}

static int s5xxx_gnss_load(struct s5xxx_modem *sm, u32 addr, const void *data,
			   u32 size)
{
	struct s5xxx_gnss_cmd msg = {
		.cmd = cpu_to_le16(GNSS_CMD_LOAD),
		.args = { cpu_to_le32(addr), 0, cpu_to_le32(size) },
	};

	memcpy_toio(sm->ipc + S5XXX_IPC_GNSS, data, size);

	return s5xxx_gnss_send(sm, &msg, sizeof(msg));
}

static int s5xxx_gnss_control(struct s5xxx_modem *sm, u32 arg0, u32 arg1)
{
	struct s5xxx_gnss_cmd msg = {
		.cmd = cpu_to_le16(GNSS_CMD_CONTROL),
		.args = { cpu_to_le32(arg0), cpu_to_le32(arg1), 0 },
	};

	return s5xxx_gnss_send(sm, &msg, sizeof(msg));
}

/*
 * Bring the receiver into reset. Powering it on when it already is in reset
 * makes it unusable until the modem is reset, so ask for its state first.
 */
static int s5xxx_gnss_reset(struct s5xxx_modem *sm)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = s5xxx_gnss_cmd(sm, GNSS_CMD_INIT);
		if (ret)
			return ret;
	}

	switch (sm->gnss_state) {
	case GNSS_STATE_RESET:
		return 0;
	case GNSS_STATE_RUNNING:
		ret = s5xxx_gnss_control(sm, GNSS_CONTROL_STOP, 0);
		break;
	default:
		ret = s5xxx_gnss_cmd(sm, GNSS_CMD_POWER_ON);
		break;
	}
	if (ret)
		return ret;

	ret = s5xxx_gnss_cmd(sm, GNSS_CMD_ASSERT_RESET);
	if (ret)
		return ret;

	return s5xxx_gnss_cmd(sm, GNSS_CMD_RELEASE_RESET);
}

static int s5xxx_gnss_start(struct s5xxx_modem *sm, const struct firmware *fw,
			    const struct firmware *config)
{
	const struct s5xxx_gnss_image *image = (const void *)fw->data;
	const void *config_data = &image->config_size;
	u32 config_size;
	int i, ret;

	if (fw->size < sizeof(*image) || fw->size > S5XXX_IPC_GNSS_SIZE)
		return -EINVAL;

	config_size = le32_to_cpu(image->config_size);
	if (config_size > fw->size - sizeof(image->magic))
		return -EINVAL;

	/* The board can have a configuration other than that of the image */
	if (config) {
		if (config->size != config_size)
			return -EINVAL;
		config_data = config->data;
	}

	ret = s5xxx_gnss_reset(sm);
	if (ret)
		return ret;

	ret = s5xxx_gnss_load(sm, 0, fw->data, fw->size);
	if (ret)
		return ret;

	ret = s5xxx_gnss_load(sm, sizeof(image->magic), config_data,
			      config_size);
	if (ret)
		return ret;

	ret = s5xxx_gnss_control(sm, GNSS_CONTROL_START,
				 GNSS_CONTROL_START_ARG);
	if (ret)
		return ret;

	for (i = 0; i < 2; i++) {
		ret = s5xxx_gnss_control(sm, GNSS_CONTROL_STATUS1, 0) ?:
		      s5xxx_gnss_control(sm, GNSS_CONTROL_STATUS2, 0) ?:
		      s5xxx_gnss_control(sm, GNSS_CONTROL_STATUS2, 0);
		if (ret)
			return ret;
	}

	return 0;
}

int s5xxx_gnss_boot(struct s5xxx_modem *sm)
{
	const struct firmware *fw, *config = NULL;
	int ret;

	guard(mutex)(&sm->gnss_lock);

	ret = s5xxx_request_firmware(sm, &fw, "kepler.bin");
	if (ret)
		return ret;
	s5xxx_request_firmware(sm, &config, "kepler_config.bin");

	WRITE_ONCE(sm->gnss_booting, true);
	ret = s5xxx_gnss_start(sm, fw, config);
	WRITE_ONCE(sm->gnss_booting, false);

	release_firmware(config);
	release_firmware(fw);

	return ret;
}

void s5xxx_gnss_init(struct s5xxx_modem *sm)
{
	mutex_init(&sm->gnss_lock);
	init_completion(&sm->gnss_reply);
}
