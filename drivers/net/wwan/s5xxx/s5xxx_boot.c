// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 boot
 *
 * Copyright (c) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (c) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The boot ROM loads the bootloader from the shared memory. The bootloader then
 * wants the link to be taken down once, and gets the rest of the firmware
 * through one of the message rings. When the firmware runs, it does a handshake
 * with commands, for which see s5xxx_irq_thread().
 */

#include <linux/array_size.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/stddef.h>
#include <linux/string.h>

#include "s5xxx.h"

#define BOOT_POLL_US		(20 * USEC_PER_MSEC)
#define BOOT_TIMEOUT_US		(4 * USEC_PER_SEC)
#define START_TIMEOUT_MS	(15 * MSEC_PER_SEC)

/* Commands of the bootloader, with the number of the section */
#define DL_SECTION_START	0xa100
#define DL_SECTION_DATA		0xa10b
#define DL_SECTION_END		0xa10d
#define DL_SECTION_VERIFY	0xa301
#define DL_FINISH		0xa400
#define DL_CMD(cmd, num)	((cmd) | ((num) << 4))

#define DL_CHUNK_SIZE		0xc000

/* Header of the frames with DL_SECTION_DATA, not all of @len is the data */
struct s5xxx_dl_data {
	__le16 cmd;
	__le16 len;
	__le32 total;
	__le32 offset;
	u8 data[];
} __packed;

struct s5xxx_dl_verify {
	__le16 cmd;
	__le16 reserved;
	__le32 crc;
} __packed;

/* Entry of the table of contents, of which the first describes the table */
struct s5xxx_toc_entry {
	char name[12];
	__le32 offset;
	__le32 load_addr;
	__le32 size;
	__le32 crc;
	__le32 misc;
} __packed;

/* What the modem has to know about the board it is on */
struct s5xxx_handover {
	u8 config[64];		/* from a file, depends on the board */
	char imei[2][16];	/* from that file, or from the bootloader */
	char signature[65];	/* from a file, signs the IMEIs */
} __packed;

static const struct s5xxx_section s5300_sections[] = {
	{ .name = NULL },
	{ .name = "MAIN", .verify = true },
	{ .name = "VSS" },
	{ .name = "APM" },
	{ .name = "NV_NORM", .file = "efs/nv_normal.bin" },
	{ .name = "NV_PROT", .file = "efs/nv_protected.bin" },
	{ .name = "REPLAY", .file = "replay_region.bin", .optional = true },
};

const struct s5xxx_variant s5300_variant = {
	.fw_dir = "google/s5300",
	.sections = s5300_sections,
	.num_sections = ARRAY_SIZE(s5300_sections),
};

static const struct s5xxx_section s5400_sections[] = {
	{ .name = NULL },
	{ .name = "PSP" },
	{ .name = "MAIN", .verify = true },
	{ .name = "APM" },
	{ .name = "VSS" },
	{ .name = "DBGCORE" },
	{ .name = "RF_CFG", .file = "rf_cfg.bin" },
	{ .name = "NV_NORM", .file = "efs/nv_normal.bin" },
	{ .name = "NV_PROT", .file = "efs/nv_protected.bin" },
	{ .name = "REPLAY", .file = "replay_region.bin", .optional = true },
};

const struct s5xxx_variant s5400_variant = {
	.fw_dir = "google/s5400",
	.sections = s5400_sections,
	.num_sections = ARRAY_SIZE(s5400_sections),
	.bl1_size = 0xb400,
};

int s5xxx_request_firmware(struct s5xxx_modem *sm, const struct firmware **fw,
			   const char *name)
{
	char *path __free(kfree) = kasprintf(GFP_KERNEL, "%s/%s",
					     sm->variant->fw_dir, name);

	if (!path)
		return -ENOMEM;

	return firmware_request_nowarn(fw, path, sm->dev);
}

static int s5xxx_find_section(const struct firmware *fw, const char *name,
			      const void **data, u32 *size, u32 *crc)
{
	const struct s5xxx_toc_entry *toc = (const void *)fw->data;
	u32 i, num, offset;

	if (fw->size < sizeof(*toc) || strncmp(toc->name, "TOC", sizeof(toc->name)))
		return -EINVAL;

	num = min_t(size_t, le32_to_cpu(toc->size), fw->size) / sizeof(*toc);

	for (i = 0; i < num; i++) {
		if (strncmp(toc[i].name, name ?: "TOC", sizeof(toc[i].name)))
			continue;

		offset = le32_to_cpu(toc[i].offset);
		*size = le32_to_cpu(toc[i].size);
		*crc = le32_to_cpu(toc[i].crc);
		if (offset > fw->size || *size > fw->size - offset)
			return -EINVAL;
		*data = fw->data + offset;

		return 0;
	}

	return -ENOENT;
}

/* The bootloader of the phones passes the IMEIs, others don't */
static int s5xxx_read_imei(struct s5xxx_modem *sm, struct s5xxx_handover *ho)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/chosen/config");
	const char *imei;

	if (!np || of_property_read_string(np, "imei1", &imei)) {
		dev_err(sm->dev, "no IMEI in handover.bin or from the bootloader\n");
		return -ENODEV;
	}
	strscpy_pad(ho->imei[0], imei);

	if (!of_property_read_string(np, "imei2", &imei))
		strscpy_pad(ho->imei[1], imei);

	return 0;
}

static int s5xxx_write_handover(struct s5xxx_modem *sm)
{
	const size_t size_imei = offsetof(struct s5xxx_handover, signature);
	struct s5xxx_handover ho = {};
	const struct firmware *fw;
	bool has_imei;
	int ret;

	ret = s5xxx_request_firmware(sm, &fw, "handover.bin");
	if (ret) {
		dev_err(sm->dev, "failed to load handover.bin: %d\n", ret);
		return ret;
	}
	/* The IMEIs can follow the configuration */
	has_imei = fw->size == size_imei;
	if (fw->size == sizeof(ho.config) || has_imei)
		memcpy(&ho, fw->data, fw->size);
	else
		ret = -EINVAL;
	release_firmware(fw);
	if (ret) {
		dev_err(sm->dev, "invalid handover.bin\n");
		return ret;
	}

	if (has_imei) {
		ho.imei[0][sizeof(ho.imei[0]) - 1] = '\0';
		ho.imei[1][sizeof(ho.imei[1]) - 1] = '\0';
		if (!ho.imei[0][0]) {
			dev_err(sm->dev, "handover.bin has no IMEI\n");
			return -EINVAL;
		}
	} else {
		ret = s5xxx_read_imei(sm, &ho);
		if (ret)
			return ret;
	}

	ret = s5xxx_request_firmware(sm, &fw, "persist/modem/cpsha");
	if (ret) {
		dev_err(sm->dev, "failed to load cpsha: %d\n", ret);
		return ret;
	}
	if (fw->size >= sizeof(ho.signature) - 1)
		memcpy(ho.signature, fw->data, sizeof(ho.signature) - 1);
	else
		ret = -EINVAL;
	release_firmware(fw);
	if (ret) {
		dev_err(sm->dev, "invalid cpsha\n");
		return ret;
	}

	memcpy_toio(sm->ipc + S5XXX_IPC_HANDOVER, &ho, sizeof(ho));

	return 0;
}

/* The memory still has what was there before the modem was reset */
static int s5xxx_init_memory(struct s5xxx_modem *sm)
{
	writel(0, sm->boot + S5XXX_BOOT_STAGE);
	memset_io(sm->boot + S5XXX_BOOT_STATUS_START, 0,
		  S5XXX_BOOT_STATUS_END - S5XXX_BOOT_STATUS_START);

	writel(S5XXX_IPC_SRINFO, sm->ipc + S5XXX_IPC_SRINFO_OFFSET);
	writel(S5XXX_IPC_CAP, sm->ipc + S5XXX_IPC_CAP_OFFSET);
	memset_io(sm->ipc + S5XXX_IPC_CAP, 0, S5XXX_IPC_CAP_SIZE);
	writel(0, sm->ipc + S5XXX_IPC_AP2CP_MSG);
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_MSG);
	writel(S5XXX_STATUS_AP_ONLINE | S5XXX_STATUS_AP_ACTIVE |
	       S5XXX_STATUS_LINK_SLEEP, sm->ipc + S5XXX_IPC_AP2CP_STATUS);
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_STATUS);

	s5xxx_net_setup_rings(sm);
	s5xxx_rings_reset(sm, S5XXX_IPC_MAGIC_BOOT);

	return s5xxx_write_handover(sm);
}

static int s5xxx_boot_rom_load(struct s5xxx_modem *sm, const void *data,
			       u32 size, u32 done)
{
	phys_addr_t addr = sm->ipc_phys + S5XXX_IPC_BOOT_IMAGE;
	u32 stage;
	int ret;

	memcpy_toio(sm->ipc + S5XXX_IPC_BOOT_IMAGE, data, size);
	writel(lower_32_bits(addr), sm->boot + S5XXX_BOOT_IMG_ADDR_LO);
	writel(upper_32_bits(addr), sm->boot + S5XXX_BOOT_IMG_ADDR_HI);
	writel(size, sm->boot + S5XXX_BOOT_IMG_SIZE);

	ret = s5xxx_ring_doorbell(sm, S5XXX_DB_MSG);
	if (ret)
		return ret;

	ret = readl_poll_timeout(sm->boot + S5XXX_BOOT_STAGE, stage,
				 stage == done, BOOT_POLL_US, BOOT_TIMEOUT_US);
	if (ret)
		dev_err(sm->dev, "boot ROM stopped at stage %#x, error %#x\n",
			stage, readl(sm->boot + S5XXX_BOOT_ERR_REPORT));

	return ret;
}

static int s5xxx_load_bootloader(struct s5xxx_modem *sm,
				 const struct firmware *fw)
{
	size_t bl1_size = sm->variant->bl1_size;
	const void *data;
	u32 size, crc;
	int ret;

	ret = s5xxx_find_section(fw, "BOOT", &data, &size, &crc);
	if (ret)
		return ret;
	if (size <= bl1_size ||
	    size > S5XXX_IPC_SRINFO - S5XXX_IPC_BOOT_IMAGE)
		return -EINVAL;

	if (!bl1_size)
		return s5xxx_boot_rom_load(sm, data, size,
					   S5XXX_BOOT_STAGE_BL1_DONE);

	ret = s5xxx_boot_rom_load(sm, data, bl1_size,
				  S5XXX_BOOT_STAGE_BL1_DONE);
	if (ret)
		return ret;

	return s5xxx_boot_rom_load(sm, data + bl1_size, size - bl1_size,
				   S5XXX_BOOT_STAGE_DONE);
}

/* The bootloader wants this before it reads or writes the shared memory */
static int s5xxx_renew_link(struct s5xxx_modem *sm)
{
	int ret, wakeup;

	writel(0, sm->boot + S5XXX_BOOT_STAGE);

	ret = s5xxx_link_down(sm);
	if (ret)
		return ret;

	ret = read_poll_timeout(gpiod_get_value_cansleep, wakeup, wakeup > 0,
				BOOT_POLL_US, BOOT_TIMEOUT_US, false,
				sm->cp2ap_wakeup);
	if (ret)
		return ret;

	ret = s5xxx_link_up(sm);
	if (ret)
		return ret;

	return s5xxx_ring_doorbell(sm, S5XXX_DB_LINK_ACK);
}

static int s5xxx_load_section(struct s5xxx_modem *sm, unsigned int num,
			      const void *data, u32 size, bool verify, u32 crc)
{
	struct s5xxx_ring *ring = &sm->rings[S5XXX_RING_RAW];
	struct s5xxx_dl_verify cmd_verify = {
		.cmd = cpu_to_le16(DL_CMD(DL_SECTION_VERIFY, num)),
		.crc = cpu_to_le32(crc),
	};
	__le32 start = cpu_to_le32(DL_CMD(DL_SECTION_START, num));
	__le32 end = cpu_to_le32(DL_CMD(DL_SECTION_END, num));
	u32 offset, len;
	int ret;

	struct s5xxx_dl_data *chunk __free(kfree) =
		kmalloc_flex(*chunk, data, DL_CHUNK_SIZE);
	if (!chunk)
		return -ENOMEM;

	ret = s5xxx_ring_send_boot(ring, &sm->boot_seq, &start, sizeof(start),
				   false);
	if (ret)
		return ret;

	for (offset = 0; offset < size; offset += len) {
		len = min_t(u32, size - offset, DL_CHUNK_SIZE);

		chunk->cmd = cpu_to_le16(DL_CMD(DL_SECTION_DATA, num));
		chunk->len = cpu_to_le16(len + sizeof(chunk->total) +
					 sizeof(chunk->offset));
		chunk->total = cpu_to_le32(size);
		chunk->offset = cpu_to_le32(offset);
		memcpy(chunk->data, data + offset, len);

		ret = s5xxx_ring_send_boot(ring, &sm->boot_seq, chunk,
					   struct_size(chunk, data, len), false);
		if (ret)
			return ret;
	}

	if (verify) {
		ret = s5xxx_ring_send_boot(ring, &sm->boot_seq, &cmd_verify,
					   sizeof(cmd_verify), false);
		if (ret)
			return ret;
	}

	return s5xxx_ring_send_boot(ring, &sm->boot_seq, &end, sizeof(end),
				    false);
}

/* Load a section that is not in the main image, but listed in its table */
static int s5xxx_load_section_file(struct s5xxx_modem *sm, unsigned int num,
				   const struct s5xxx_section *section,
				   u32 toc_size)
{
	const struct firmware *fw;
	void *padded;
	int ret;

	ret = s5xxx_request_firmware(sm, &fw, section->file);
	if (!section->optional) {
		if (ret)
			return ret;
		ret = s5xxx_load_section(sm, num, fw->data, fw->size, false, 0);
		release_firmware(fw);
		return ret;
	}

	/* The bootloader wants the size of the table, and all sections */
	padded = kvzalloc(toc_size, GFP_KERNEL);
	if (padded && !ret)
		memcpy(padded, fw->data, min_t(size_t, fw->size, toc_size));
	if (!ret)
		release_firmware(fw);
	if (!padded)
		return -ENOMEM;

	ret = s5xxx_load_section(sm, num, padded, toc_size, false, 0);
	kvfree(padded);

	return ret;
}

static int s5xxx_load_firmware(struct s5xxx_modem *sm, const struct firmware *fw)
{
	struct s5xxx_ring *ring = &sm->rings[S5XXX_RING_RAW];
	__le32 finish = cpu_to_le32(DL_FINISH);
	unsigned int i;
	int ret;

	for (i = 0; i < sm->variant->num_sections; i++) {
		const struct s5xxx_section *section = &sm->variant->sections[i];
		const void *data;
		u32 size, crc;

		ret = s5xxx_find_section(fw, section->name, &data, &size, &crc);
		if (section->file)
			ret = s5xxx_load_section_file(sm, i + 1, section,
						      ret ? 0 : size);
		else if (!ret)
			ret = s5xxx_load_section(sm, i + 1, data, size,
						 section->verify, crc);
		if (ret) {
			dev_err(sm->dev, "failed to load section %s: %d\n",
				section->name ?: "TOC", ret);
			return ret;
		}
	}

	return s5xxx_ring_send_boot(ring, &sm->boot_seq, &finish,
				    sizeof(finish), true);
}

/* Boot a modem that has been reset, up to the command PHONE_START */
int s5xxx_boot(struct s5xxx_modem *sm)
{
	const struct firmware *fw;
	const char *fw_name;
	int ret;

	ret = of_property_read_string(sm->dev->of_node, "firmware-name",
				      &fw_name);
	if (ret) {
		dev_err(sm->dev, "no firmware-name\n");
		return ret;
	}

	ret = request_firmware(&fw, fw_name, sm->dev);
	if (ret)
		return ret;

	sm->boot_seq = 0;

	ret = s5xxx_init_memory(sm);
	if (ret)
		goto out_release;

	ret = s5xxx_load_bootloader(sm, fw);
	if (ret) {
		dev_err(sm->dev, "failed to load the bootloader: %d\n", ret);
		goto out_release;
	}

	ret = s5xxx_renew_link(sm);
	if (ret) {
		dev_err(sm->dev, "failed to renew the link: %d\n", ret);
		goto out_release;
	}

	ret = s5xxx_load_firmware(sm, fw);
	if (ret)
		goto out_release;

	if (!wait_for_completion_timeout(&sm->started,
					 msecs_to_jiffies(START_TIMEOUT_MS))) {
		dev_err(sm->dev, "the firmware did not start\n");
		ret = -ETIMEDOUT;
	}

out_release:
	release_firmware(fw);

	return ret;
}
