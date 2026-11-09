/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * NXP Wireless LAN device driver: PCIe specific definitions
 *
 * Copyright 2026 NXP
 */

#ifndef _NXPWIFI_PCIE_H
#define _NXPWIFI_PCIE_H

#include <linux/pci.h>
#include <linux/interrupt.h>
#include "main.h"

/* IW693/AW693 is a dual-MAC chip: both PCI functions are Wi-Fi MACs */
#define PCIE_DEVICE_ID_IW693_FN0	0x3003	/* primary MAC */
#define PCIE_DEVICE_ID_IW693_FN1	0x3004	/* second MAC */

/* Single firmware image, downloaded through FN0 only */
#define IW693_PCIE_WLAN_FW_NAME		"nxp/pcieaw693_wlan_v1.bin.se"

/*
 * Register map. All offsets are relative to BAR2.
 */
#define IW693_DEV_ID_REG		0x0000

/* CPU (device) interrupt registers */
#define IW693_CPU_INT_EVENT		0x1C20
#define IW693_CPU_INT_STATUS		0x1C24
#define IW693_HOST_INT_SEL		0x1C58

/* Scratch registers */
#define IW693_SCRATCH_0_REG		0x1C60
#define IW693_SCRATCH_1_REG		0x1C64
#define IW693_SCRATCH_2_REG		0x1C68
#define IW693_SCRATCH_3_REG		0x1C6C
#define IW693_SCRATCH_6_REG		0x1C78
#define IW693_SCRATCH_7_REG		0x1C7C
#define IW693_SCRATCH_8_REG		0x1C80
#define IW693_SCRATCH_11_REG		0x1C8C
#define IW693_SCRATCH_12_REG		0x1C90
#define IW693_SCRATCH_13_REG		0x1C94

/* Host interrupt registers */
#define IW693_HOST_INT_STATUS		0x3C44
#define IW693_HOST_INT_MASK		0x3C48
#define IW693_HOST_INT_STATUS_MASK	0x3C50

/* Firmware reset */
#define IW693_FW_RESET_REG		IW693_SCRATCH_13_REG
#define IW693_FW_RESET_VAL		0x98

/* Driver-ready handshake and firmware-ready status */
#define IW693_DRV_READY_REG		IW693_SCRATCH_12_REG
#define IW693_DRV_READY_SIGNATURE	0xfedcba00
#define IW693_FIRMWARE_READY		0xfedcba00

/* Doorbell bit in CPU_INT_EVENT / CPU_INT_STATUS */
#define IW693_CPU_INTR_DOOR_BELL	BIT(1)

/* Largest firmware block the bootrom may request */
#define IW693_WLAN_UPLD_SIZE		(3 * 1024)

/* Host interrupt status bits */
#define IW693_HOST_INTR_DNLD_DONE	BIT(0)	/* TX data done */
#define IW693_HOST_INTR_CMD_DNLD	BIT(7)	/* command/VDLL downloaded */
#define IW693_HOST_INTR_UPLD_RDY	BIT(16)	/* RX data ready */
#define IW693_HOST_INTR_EVENT_RDY	BIT(17)	/* event ready */
#define IW693_HOST_INTR_CMD_DONE	BIT(25)	/* command response ready */

#define IW693_HOST_INTR_MASK		(IW693_HOST_INTR_DNLD_DONE | \
					 IW693_HOST_INTR_UPLD_RDY  | \
					 IW693_HOST_INTR_EVENT_RDY | \
					 IW693_HOST_INTR_CMD_DONE  | \
					 IW693_HOST_INTR_CMD_DNLD)

/* Interrupts routed to the host MSI through HOST_INT_SEL */
#define IW693_HOST_INTR_SEL_MASK	(IW693_HOST_INTR_DNLD_DONE | \
					 IW693_HOST_INTR_EVENT_RDY | \
					 IW693_HOST_INTR_CMD_DONE)

struct pcie_card {
	struct pci_dev		*dev;
	struct nxpwifi_adapter	*adapter;
	struct completion	fw_done;

	/* FN1 is the second MAC: it never downloads firmware */
	bool			second_mac;

	/* BAR2: control registers */
	void __iomem		*pci_mmap1;
};

#endif /* _NXPWIFI_PCIE_H */
