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
#define IW693_CPU_INTR_SLEEP_CFM_DONE	BIT(2)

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

/*
 * ADMA channel/queue register blocks.
 */
#define ADMA_CHAN0_Q0			0x10000	/* TX data */
#define ADMA_CHAN1_Q0			0x10800	/* RX data */
#define ADMA_CHAN1_Q1			0x10880	/* event */
#define ADMA_CHAN2_Q0			0x11000	/* command */
#define ADMA_CHAN2_Q1			0x11080	/* command response */

/* Per-queue register offsets */
#define ADMA_SRC_LOW			0x0004
#define ADMA_SRC_HIGH			0x0008
#define ADMA_DST_LOW			0x000C
#define ADMA_DST_HIGH			0x0010
#define ADMA_SRC_RW_PTR			0x0014
#define ADMA_DST_RW_PTR			0x0018
#define ADMA_INT_MAPPING		0x001C
#define ADMA_SRC_INT_STATUS_MASK	0x0024
#define ADMA_SRC_INT_MASK		0x0028
#define ADMA_DST_INT_STATUS_MASK	0x0030
#define ADMA_DST_INT_MASK		0x0034
#define ADMA_DST_INT_STATUS		0x0038

/* ADMA INT_MAPPING values */
#define ADMA_DEST_INT_TO_DEVICE		BIT(0)
#define ADMA_DEST_INT_TO_HOST		BIT(1)
#define ADMA_DEF_INT_MASK		BIT(0)

/* Transfer direction of a channel */
#define ADMA_HOST_TO_DEVICE		0
#define ADMA_DEVICE_TO_HOST		1

/*
 * ADMA read/write pointer encoding. A ring queue has one shared pointer
 * register. For the TX ring the firmware publishes its read pointer in
 * bits [27:16]; for the RX and event rings the firmware publishes its
 * produce pointer there and the host writes its own pointer in the low
 * bits.
 */
#define ADMA_Q_RD_PTR_SHIFT		16
#define ADMA_RW_PTR_WRAP_MASK		0x00001FFF

/* Ring pointer registers */
#define IW693_TXBD_RDPTR		(ADMA_CHAN0_Q0 + ADMA_SRC_RW_PTR)
#define IW693_TXBD_WRPTR		(ADMA_CHAN0_Q0 + ADMA_SRC_RW_PTR)
#define IW693_RXBD_RDPTR		(ADMA_CHAN1_Q0 + ADMA_DST_RW_PTR)
#define IW693_RXBD_WRPTR		(ADMA_CHAN1_Q0 + ADMA_DST_RW_PTR)
#define IW693_EVTBD_RDPTR		(ADMA_CHAN1_Q1 + ADMA_DST_RW_PTR)
#define IW693_EVTBD_WRPTR		(ADMA_CHAN1_Q1 + ADMA_DST_RW_PTR)

/*
 * Ring sizes. They must match the sizes passed to the firmware in
 * HOST_CMD_PCIE_ADMA_INIT.
 */
#define NXPWIFI_PCIE_TXBD_NUM		128
#define NXPWIFI_PCIE_RXBD_NUM		128
#define NXPWIFI_PCIE_EVTBD_NUM		8

/* ADMA dual-descriptor buffer descriptor */
struct nxpwifi_pcie_buf_desc {
	__le16	len;		/* buffer length */
	__le16	flags;		/* NXPWIFI_ADMA_BD_FLAG_* */
	__le16	pkt_size;	/* packet size */
	__le16	reserved;
	__le64	paddr;		/* DMA address of the buffer */
} __packed;

#define NXPWIFI_ADMA_BD_FLAG_SOP	BIT(0)
#define NXPWIFI_ADMA_BD_FLAG_EOP	BIT(1)
#define NXPWIFI_ADMA_BD_FLAG_INT_EN	BIT(2)
#define NXPWIFI_ADMA_BD_FLAG_SRC_HOST	BIT(3)
#define NXPWIFI_ADMA_BD_FLAG_DST_HOST	BIT(4)

#define NXPWIFI_ADMA_INVALID_IDX	0xffffffff

struct pcie_card {
	struct pci_dev		*dev;
	struct nxpwifi_adapter	*adapter;
	struct completion	fw_done;

	/* FN1 is the second MAC: it never downloads firmware */
	bool			second_mac;

	/* Adapter stopped for a suspend without wakeup */
	bool			pm_down;

	/* BAR2: control registers */
	void __iomem		*pci_mmap1;

	/* TX data ring */
	struct nxpwifi_pcie_buf_desc	*txbd_ring_vbase;
	dma_addr_t			 txbd_ring_pbase;
	struct sk_buff			*tx_buf_list[NXPWIFI_PCIE_TXBD_NUM];
	u32				 txbd_wrptr;
	u32				 txbd_rdptr;
	/* Descriptors queued to the firmware and not yet reclaimed */
	u32				 txbd_pending;
	/* TX ring slot that last had INT_EN set */
	u32				 last_write_index_with_irq;
	/* There is no TX-done interrupt: poll for completion */
	struct timer_list		 tx_poll_timer;

	/* RX data ring */
	struct nxpwifi_pcie_buf_desc	*rxbd_ring_vbase;
	dma_addr_t			 rxbd_ring_pbase;
	struct sk_buff			*rx_buf_list[NXPWIFI_PCIE_RXBD_NUM];
	u32				 rxbd_wrptr;
	u32				 rxbd_rdptr;

	/* Event ring */
	struct nxpwifi_pcie_buf_desc	*evtbd_ring_vbase;
	dma_addr_t			 evtbd_ring_pbase;
	struct sk_buff			*evt_buf_list[NXPWIFI_PCIE_EVTBD_NUM];
	u32				 evtbd_wrptr;
	u32				 evtbd_rdptr;
	/* A VDLL block is in flight; cleared by the CMD_DNLD interrupt */
	bool				 vdll_pending;

	/* Command response buffer */
	struct sk_buff		*cmd_resp_buf;
	dma_addr_t		 cmd_resp_buf_pa;
	/*
	 * Commands and VDLL blocks are copied to this coherent buffer
	 * before the firmware is told to fetch them.
	 */
	void			*cmd_bounce_vbase;
	dma_addr_t		 cmd_bounce_pa;
};

#endif /* _NXPWIFI_PCIE_H */
