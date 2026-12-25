/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SHANNON_H_
#define _SHANNON_H_

#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/string.h>

/* A file of the device's own, in the directory of the image FW_NAME */
static inline char *shannon_fw_path(const char *fw_name, const char *file)
{
	const char *slash = strrchr(fw_name, '/');
	int dir = slash ? slash - fw_name + 1 : 0;

	return kasprintf(GFP_KERNEL, "%.*s%s", dir, fw_name, file);
}

extern struct pci_driver shannon_pci_driver;

void shannon_rom_start(struct pci_dev *pdev);
int shannon_pci_boot(struct pci_dev *pdev, const char *fw_name);
void shannon_pci_set_waker(struct pci_dev *pdev, void (*wake)(void *ctx),
			   void *ctx);
int shannon_pci_link_release(struct pci_dev *pdev);
void shannon_pci_link_restored(struct pci_dev *pdev);

/*
 * The handover block, at a fixed place in the shared memory: the board's
 * IDs as the bootloader reports them, the IMEIs and a signature.
 */
struct shannon_handover {
	__le32 version;
	__le32 platform;
	__le32 revision;
	__le32 major;
	__le16 minor;
	__le16 pad0;
	__le32 modem_sku;
	__le16 modem_hw;
	__le16 pad1;
	__le32 cpinfo[3];
	__le32 rf_sub;
	__le32 rf_config;
	__le16 product;
	__le16 pad2;
	__le32 stage;
	__le16 variant;
	__le16 pad3;
	__le32 build_magic;
	char cpid[2][16];
	char cpsig[65];
} __packed;
static_assert(sizeof(struct shannon_handover) == 0xa1);

void shannon_shm_boot_init(void __iomem *shm, const struct shannon_handover *hb,
			   bool pcie_boot);

#endif /* _SHANNON_H_ */
