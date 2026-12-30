// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP Wireless LAN device driver: PCIe specific handling
 *
 * Copyright 2026 NXP
 */

#include <linux/firmware.h>
#include <linux/completion.h>
#include <linux/pci.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include "cfg.h"
#include "util.h"
#include "fw.h"
#include "main.h"
#include "wmm.h"
#include "11n.h"
#include "pcie.h"

#define PCIE_VERSION	"1.0"

static struct nxpwifi_if_ops pcie_ops;

static const struct pci_device_id nxpwifi_pcie_id_tbl[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_PHILIPS, PCIE_DEVICE_ID_IW693_FN0) },
	{ PCI_DEVICE(PCI_VENDOR_ID_PHILIPS, PCIE_DEVICE_ID_IW693_FN1) },
	{ }
};
MODULE_DEVICE_TABLE(pci, nxpwifi_pcie_id_tbl);

/* All control registers live in BAR2 */
static u32 nxpwifi_pcie_read_reg(struct pcie_card *card, u32 reg)
{
	return ioread32(card->pci_mmap1 + reg);
}

static void nxpwifi_pcie_write_reg(struct pcie_card *card, u32 reg, u32 val)
{
	iowrite32(val, card->pci_mmap1 + reg);
}

/*
 * Once the sleep-confirm handshake has started, the firmware may power down
 * its bus interface (auto deep sleep). A host read then never completes:
 * the root port reports a completion timeout, the read returns all ones and
 * the link goes down. Do not touch the device until it has woken up again,
 * which an interrupt from it or the explicit wakeup() read signals.
 */
static bool nxpwifi_pcie_fw_asleep(struct nxpwifi_adapter *adapter)
{
	return adapter->ps_state == PS_STATE_SLEEP ||
	       adapter->ps_state == PS_STATE_SLEEP_CFM;
}

static int nxpwifi_pcie_enable_host_int(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	/*
	 * HOST_INT_SEL routes the ADMA "done" interrupts (command response,
	 * event, ...) to the host MSI. Without it only CMD_DNLD is raised
	 * and every command response is lost.
	 */
	nxpwifi_pcie_write_reg(card, IW693_HOST_INT_STATUS_MASK,
			       IW693_HOST_INTR_MASK);
	nxpwifi_pcie_write_reg(card, IW693_HOST_INT_SEL,
			       IW693_HOST_INTR_SEL_MASK);
	nxpwifi_pcie_write_reg(card, IW693_HOST_INT_MASK, IW693_HOST_INTR_MASK);

	return 0;
}

static void nxpwifi_pcie_disable_host_int(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	nxpwifi_pcie_write_reg(card, IW693_HOST_INT_MASK, 0);
}

/* Poll until the firmware reports ready, @poll_num * 10 ms at most */
static int nxpwifi_pcie_check_fw_status(struct nxpwifi_adapter *adapter,
					u32 poll_num)
{
	struct pcie_card *card = adapter->card;
	u32 firmware_stat;
	int ret;

	ret = read_poll_timeout(nxpwifi_pcie_read_reg, firmware_stat,
				firmware_stat == IW693_FIRMWARE_READY,
				10000, (u64)poll_num * 10000, false,
				card, IW693_SCRATCH_3_REG);
	if (ret) {
		nxpwifi_dbg(adapter, ERROR,
			    "FW not ready: scratch3=0x%08x\n", firmware_stat);
		return -ETIMEDOUT;
	}

	return 0;
}

/*
 * Both functions share one firmware image and either may get here first.
 * Whoever finds SCRATCH_3 clear becomes the winner and downloads; a non-zero
 * value means the other function is already doing it.
 */
static int nxpwifi_pcie_check_winner_status(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	u32 winner;

	winner = nxpwifi_pcie_read_reg(card, IW693_SCRATCH_3_REG);
	adapter->winner = !winner;

	return 0;
}

/*
 * Download the firmware with the bootrom "pull" protocol: the bootrom
 * publishes the length of the next block in scratch2, the host copies that
 * block into a DMA buffer, passes its address in scratch0/1 and rings the
 * doorbell. The bootrom reports a length of 0 once the image is complete.
 */
static int nxpwifi_pcie_prog_fw(struct nxpwifi_adapter *adapter,
				struct nxpwifi_fw_image *fw)
{
	struct pcie_card *card = adapter->card;
	const u8 *fw_data = fw->fw_buf;
	u32 fw_len = fw->fw_len;
	u32 offset = 0;
	dma_addr_t blk_pa;
	void *blk_buf;
	int ret = 0;

	nxpwifi_dbg(adapter, INFO, "downloading FW (%u bytes)\n", fw_len);

	blk_buf = dma_alloc_coherent(&card->dev->dev, IW693_WLAN_UPLD_SIZE,
				     &blk_pa, GFP_KERNEL);
	if (!blk_buf)
		return -ENOMEM;

	/* Tell the bootrom the host is ready to feed firmware */
	nxpwifi_pcie_write_reg(card, IW693_DRV_READY_REG,
			       IW693_DRV_READY_SIGNATURE);

	while (offset < fw_len) {
		u32 len, txlen, status, tries;

		/*
		 * On the first block scratch2 can read a reset value
		 * (0xffffffff) or a transient 0 until the bootrom is ready,
		 * so wait for a plausible length. For later blocks 0 means
		 * the image has been consumed. Bit 0 is a CRC retry flag.
		 */
		len = 0;
		for (tries = 0; tries < 100000; tries++) {
			len = nxpwifi_pcie_read_reg(card, IW693_SCRATCH_2_REG);
			if ((len & ~BIT(0)) <= IW693_WLAN_UPLD_SIZE &&
			    (offset != 0 || (len & ~BIT(0)) != 0))
				break;
			usleep_range(10, 20);
		}
		if ((len & ~BIT(0)) > IW693_WLAN_UPLD_SIZE) {
			nxpwifi_dbg(adapter, ERROR,
				    "FW dnld: timeout/bad len 0x%08x\n", len);
			ret = -ETIMEDOUT;
			goto done;
		}
		if (!len)
			break;

		if (len & BIT(0)) {
			/* CRC error: resend the previous block */
			len &= ~BIT(0);
			txlen = 0;
		} else {
			txlen = min(len, fw_len - offset);
			memcpy(blk_buf, fw_data + offset, txlen);
		}

		nxpwifi_pcie_write_reg(card, IW693_SCRATCH_0_REG,
				       lower_32_bits(blk_pa));
		nxpwifi_pcie_write_reg(card, IW693_SCRATCH_1_REG,
				       upper_32_bits(blk_pa));
		nxpwifi_pcie_write_reg(card, IW693_SCRATCH_2_REG, txlen);
		nxpwifi_pcie_write_reg(card, IW693_CPU_INT_EVENT,
				       IW693_CPU_INTR_DOOR_BELL);

		/* The doorbell bit clears once the block has been fetched */
		for (tries = 0; tries < 10000; tries++) {
			status = nxpwifi_pcie_read_reg(card,
						       IW693_CPU_INT_STATUS);
			if (!(status & IW693_CPU_INTR_DOOR_BELL))
				break;
			usleep_range(10, 20);
		}
		if (status & IW693_CPU_INTR_DOOR_BELL) {
			nxpwifi_dbg(adapter, ERROR,
				    "FW dnld: doorbell stuck at offset %u\n",
				    offset);
			ret = -ETIMEDOUT;
			goto done;
		}

		offset += txlen;
	}

	/* Wait for the firmware to signal that it is running */
	for (offset = 0; offset < 300; offset++) {
		if (nxpwifi_pcie_read_reg(card, IW693_SCRATCH_3_REG) ==
		    IW693_FIRMWARE_READY) {
			nxpwifi_dbg(adapter, MSG, "FW download complete\n");
			goto done;
		}
		usleep_range(10000, 20000);
	}

	nxpwifi_dbg(adapter, ERROR, "FW download: completion timeout\n");
	ret = -ETIMEDOUT;

done:
	dma_free_coherent(&card->dev->dev, IW693_WLAN_UPLD_SIZE,
			  blk_buf, blk_pa);
	return ret;
}

/*
 * There is no per-frame TX-done interrupt (the firmware bypasses it on the
 * host->device channel), so while descriptors are pending a timer wakes the
 * main work, which then polls the firmware read pointer. The timer only
 * kicks main_work; the reclaim itself runs from process_int_status().
 */
static void nxpwifi_pcie_tx_poll_timer_fn(struct timer_list *t)
{
	struct pcie_card *card = timer_container_of(card, t, tx_poll_timer);
	struct nxpwifi_adapter *adapter = card->adapter;
	unsigned long flags;

	if (!adapter)
		return;

	spin_lock_irqsave(&adapter->int_lock, flags);
	adapter->int_status = 1;
	spin_unlock_irqrestore(&adapter->int_lock, flags);

	nxpwifi_queue_work(adapter, &adapter->main_work);
}

/*
 * Ring allocation.
 *
 * The TX ring is host->device. The RX and event rings are device->host: the
 * host owns their write pointer and must start it at the ring size. A write
 * pointer of 0 means "ring full" to the firmware, which then never delivers
 * anything.
 */
static int nxpwifi_pcie_alloc_txbd_ring(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	size_t size = sizeof(struct nxpwifi_pcie_buf_desc) *
		      NXPWIFI_PCIE_TXBD_NUM;

	card->txbd_ring_vbase = dma_alloc_coherent(&card->dev->dev, size,
						   &card->txbd_ring_pbase,
						   GFP_KERNEL);
	if (!card->txbd_ring_vbase)
		return -ENOMEM;

	card->txbd_wrptr = 0;
	card->txbd_rdptr = 0;
	card->txbd_pending = 0;
	card->last_write_index_with_irq = NXPWIFI_ADMA_INVALID_IDX;

	return 0;
}

static void nxpwifi_pcie_free_txbd_ring(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	size_t size = sizeof(struct nxpwifi_pcie_buf_desc) *
		      NXPWIFI_PCIE_TXBD_NUM;
	int i;

	for (i = 0; i < NXPWIFI_PCIE_TXBD_NUM; i++) {
		struct sk_buff *skb = card->tx_buf_list[i];

		if (!skb)
			continue;

		dma_unmap_single(&card->dev->dev,
				 le64_to_cpu(card->txbd_ring_vbase[i].paddr),
				 skb->len, DMA_TO_DEVICE);
		dev_kfree_skb_any(skb);
		card->tx_buf_list[i] = NULL;
	}
	card->txbd_pending = 0;

	if (card->txbd_ring_vbase)
		dma_free_coherent(&card->dev->dev, size,
				  card->txbd_ring_vbase,
				  card->txbd_ring_pbase);
	card->txbd_ring_vbase = NULL;
}

/* Map @skb and hand event descriptor @idx to the firmware */
static int nxpwifi_pcie_evt_ring_attach(struct nxpwifi_adapter *adapter,
					u32 idx)
{
	struct pcie_card *card = adapter->card;
	struct nxpwifi_pcie_buf_desc *bd = &card->evtbd_ring_vbase[idx];
	struct sk_buff *skb;
	dma_addr_t pa;

	skb = dev_alloc_skb(MAX_EVENT_SIZE);
	if (!skb)
		return -ENOMEM;

	pa = dma_map_single(&card->dev->dev, skb->data, MAX_EVENT_SIZE,
			    DMA_FROM_DEVICE);
	if (dma_mapping_error(&card->dev->dev, pa)) {
		dev_kfree_skb_any(skb);
		return -EIO;
	}

	card->evt_buf_list[idx] = skb;
	bd->paddr = cpu_to_le64(pa);
	bd->len = cpu_to_le16(MAX_EVENT_SIZE);
	bd->flags = cpu_to_le16(NXPWIFI_ADMA_BD_FLAG_INT_EN |
				NXPWIFI_ADMA_BD_FLAG_DST_HOST);
	bd->pkt_size = 0;
	bd->reserved = 0;

	return 0;
}

static int nxpwifi_pcie_alloc_evtbd_ring(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	size_t size = sizeof(struct nxpwifi_pcie_buf_desc) *
		      NXPWIFI_PCIE_EVTBD_NUM;
	int i, ret;

	card->evtbd_ring_vbase = dma_alloc_coherent(&card->dev->dev, size,
						    &card->evtbd_ring_pbase,
						    GFP_KERNEL);
	if (!card->evtbd_ring_vbase)
		return -ENOMEM;

	for (i = 0; i < NXPWIFI_PCIE_EVTBD_NUM; i++) {
		ret = nxpwifi_pcie_evt_ring_attach(adapter, i);
		if (ret)
			return ret;
	}

	card->evtbd_rdptr = 0;
	card->evtbd_wrptr = NXPWIFI_PCIE_EVTBD_NUM;

	return 0;
}

static void nxpwifi_pcie_free_evtbd_ring(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	size_t size = sizeof(struct nxpwifi_pcie_buf_desc) *
		      NXPWIFI_PCIE_EVTBD_NUM;
	int i;

	for (i = 0; i < NXPWIFI_PCIE_EVTBD_NUM; i++) {
		if (!card->evt_buf_list[i])
			continue;

		dma_unmap_single(&card->dev->dev,
				 le64_to_cpu(card->evtbd_ring_vbase[i].paddr),
				 MAX_EVENT_SIZE, DMA_FROM_DEVICE);
		dev_kfree_skb_any(card->evt_buf_list[i]);
		card->evt_buf_list[i] = NULL;
	}

	if (card->evtbd_ring_vbase)
		dma_free_coherent(&card->dev->dev, size,
				  card->evtbd_ring_vbase,
				  card->evtbd_ring_pbase);
	card->evtbd_ring_vbase = NULL;
}

/* Map @skb and hand RX descriptor @idx to the firmware */
static int nxpwifi_pcie_rx_ring_attach_skb(struct nxpwifi_adapter *adapter,
					   u32 idx, struct sk_buff *skb)
{
	struct pcie_card *card = adapter->card;
	struct nxpwifi_pcie_buf_desc *bd = &card->rxbd_ring_vbase[idx];
	dma_addr_t pa;

	pa = dma_map_single(&card->dev->dev, skb->data,
			    NXPWIFI_RX_DATA_BUF_SIZE, DMA_FROM_DEVICE);
	if (dma_mapping_error(&card->dev->dev, pa)) {
		card->rx_buf_list[idx] = NULL;
		return -EIO;
	}

	card->rx_buf_list[idx] = skb;
	bd->paddr = cpu_to_le64(pa);
	bd->len = cpu_to_le16(NXPWIFI_RX_DATA_BUF_SIZE);
	bd->flags = cpu_to_le16(NXPWIFI_ADMA_BD_FLAG_INT_EN |
				NXPWIFI_ADMA_BD_FLAG_DST_HOST);
	bd->pkt_size = 0;
	bd->reserved = 0;

	return 0;
}

static int nxpwifi_pcie_rx_ring_attach(struct nxpwifi_adapter *adapter,
				       u32 idx)
{
	struct pcie_card *card = adapter->card;
	struct sk_buff *skb;

	skb = nxpwifi_alloc_dma_align_buf(NXPWIFI_RX_DATA_BUF_SIZE, GFP_ATOMIC);
	if (!skb) {
		card->rx_buf_list[idx] = NULL;
		return -ENOMEM;
	}

	if (nxpwifi_pcie_rx_ring_attach_skb(adapter, idx, skb)) {
		dev_kfree_skb_any(skb);
		return -EIO;
	}

	return 0;
}

static int nxpwifi_pcie_alloc_rxbd_ring(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	size_t size = sizeof(struct nxpwifi_pcie_buf_desc) *
		      NXPWIFI_PCIE_RXBD_NUM;
	int i;

	card->rxbd_ring_vbase = dma_alloc_coherent(&card->dev->dev, size,
						   &card->rxbd_ring_pbase,
						   GFP_KERNEL);
	if (!card->rxbd_ring_vbase)
		return -ENOMEM;

	for (i = 0; i < NXPWIFI_PCIE_RXBD_NUM; i++) {
		if (nxpwifi_pcie_rx_ring_attach(adapter, i))
			return -ENOMEM;
	}

	card->rxbd_wrptr = NXPWIFI_PCIE_RXBD_NUM;
	card->rxbd_rdptr = 0;

	return 0;
}

static void nxpwifi_pcie_free_rxbd_ring(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	size_t size = sizeof(struct nxpwifi_pcie_buf_desc) *
		      NXPWIFI_PCIE_RXBD_NUM;
	int i;

	for (i = 0; i < NXPWIFI_PCIE_RXBD_NUM; i++) {
		if (!card->rx_buf_list[i])
			continue;

		dma_unmap_single(&card->dev->dev,
				 le64_to_cpu(card->rxbd_ring_vbase[i].paddr),
				 NXPWIFI_RX_DATA_BUF_SIZE, DMA_FROM_DEVICE);
		dev_kfree_skb_any(card->rx_buf_list[i]);
		card->rx_buf_list[i] = NULL;
	}

	if (card->rxbd_ring_vbase)
		dma_free_coherent(&card->dev->dev, size,
				  card->rxbd_ring_vbase,
				  card->rxbd_ring_pbase);
	card->rxbd_ring_vbase = NULL;
}

enum nxpwifi_adma_type {
	NXPWIFI_ADMA_TX_DATA,
	NXPWIFI_ADMA_RX_DATA,
	NXPWIFI_ADMA_EVENT,
	NXPWIFI_ADMA_CMD,
	NXPWIFI_ADMA_CMDRESP,
};

/*
 * Program one ADMA channel.
 *
 * The data, RX and event channels use dual-descriptor BD rings; the command
 * and command-response channels are "direct" (a single buffer). The ring
 * base is written on every call. The interrupt routing and masks are
 * one-time settings, written only when @init is set, so that re-arming the
 * command-response buffer for each command leaves them alone. The
 * DMA_CFG/DMA_CFG2 registers are owned by the firmware, which sets them up
 * when it processes HOST_CMD_PCIE_ADMA_INIT.
 */
static void nxpwifi_pcie_init_adma(struct nxpwifi_adapter *adapter,
				   enum nxpwifi_adma_type type,
				   dma_addr_t pbase, bool init)
{
	struct pcie_card *card = adapter->card;
	bool dual_desc = type != NXPWIFI_ADMA_CMD &&
			 type != NXPWIFI_ADMA_CMDRESP;
	u32 q_addr;
	u8 direction;

	switch (type) {
	case NXPWIFI_ADMA_TX_DATA:
		q_addr = ADMA_CHAN0_Q0;
		direction = ADMA_HOST_TO_DEVICE;
		break;
	case NXPWIFI_ADMA_RX_DATA:
		q_addr = ADMA_CHAN1_Q0;
		direction = ADMA_DEVICE_TO_HOST;
		break;
	case NXPWIFI_ADMA_EVENT:
		q_addr = ADMA_CHAN1_Q1;
		direction = ADMA_DEVICE_TO_HOST;
		break;
	case NXPWIFI_ADMA_CMD:
		q_addr = ADMA_CHAN2_Q0;
		direction = ADMA_HOST_TO_DEVICE;
		break;
	case NXPWIFI_ADMA_CMDRESP:
		q_addr = ADMA_CHAN2_Q1;
		direction = ADMA_DEVICE_TO_HOST;
		break;
	default:
		return;
	}

	if (init) {
		u32 int_mapping = 0;

		if (dual_desc)
			int_mapping = direction == ADMA_HOST_TO_DEVICE ?
				      ADMA_DEST_INT_TO_DEVICE :
				      ADMA_DEST_INT_TO_HOST;
		nxpwifi_pcie_write_reg(card, q_addr + ADMA_INT_MAPPING,
				       int_mapping);
	}

	if (direction == ADMA_HOST_TO_DEVICE) {
		nxpwifi_pcie_write_reg(card, q_addr + ADMA_SRC_LOW,
				       lower_32_bits(pbase));
		nxpwifi_pcie_write_reg(card, q_addr + ADMA_SRC_HIGH,
				       upper_32_bits(pbase));
		if (init) {
			nxpwifi_pcie_write_reg(card, q_addr +
					       ADMA_SRC_INT_STATUS_MASK,
					       ADMA_DEF_INT_MASK);
			nxpwifi_pcie_write_reg(card,
					       q_addr + ADMA_SRC_INT_MASK,
					       ADMA_DEF_INT_MASK);
		}
	} else {
		nxpwifi_pcie_write_reg(card, q_addr + ADMA_DST_LOW,
				       lower_32_bits(pbase));
		nxpwifi_pcie_write_reg(card, q_addr + ADMA_DST_HIGH,
				       upper_32_bits(pbase));
		if (init && dual_desc) {
			nxpwifi_pcie_write_reg(card, q_addr +
					       ADMA_DST_INT_STATUS_MASK,
					       ADMA_DEF_INT_MASK);
			nxpwifi_pcie_write_reg(card,
					       q_addr + ADMA_DST_INT_MASK,
					       ADMA_DEF_INT_MASK);
		}
	}
}

static void nxpwifi_pcie_init_adma_rings(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	nxpwifi_pcie_init_adma(adapter, NXPWIFI_ADMA_TX_DATA,
			       card->txbd_ring_pbase, true);
	nxpwifi_pcie_init_adma(adapter, NXPWIFI_ADMA_RX_DATA,
			       card->rxbd_ring_pbase, true);
	nxpwifi_pcie_init_adma(adapter, NXPWIFI_ADMA_EVENT,
			       card->evtbd_ring_pbase, true);
	nxpwifi_pcie_init_adma(adapter, NXPWIFI_ADMA_CMD, 0, true);
	nxpwifi_pcie_init_adma(adapter, NXPWIFI_ADMA_CMDRESP,
			       card->cmd_resp_buf_pa, true);
}

static int nxpwifi_pcie_init(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	int ret;

	adapter->dev = &card->dev->dev;
	adapter->second_mac = card->second_mac;
	card->adapter = adapter;
	timer_setup(&card->tx_poll_timer, nxpwifi_pcie_tx_poll_timer_fn, 0);
	strscpy(adapter->fw_name, IW693_PCIE_WLAN_FW_NAME,
		sizeof(adapter->fw_name));

	card->cmd_resp_buf = dev_alloc_skb(NXPWIFI_SIZE_OF_CMD_BUFFER);
	if (!card->cmd_resp_buf)
		return -ENOMEM;

	card->cmd_resp_buf_pa = dma_map_single(&card->dev->dev,
					       card->cmd_resp_buf->data,
					       NXPWIFI_SIZE_OF_CMD_BUFFER,
					       DMA_FROM_DEVICE);
	if (dma_mapping_error(&card->dev->dev, card->cmd_resp_buf_pa)) {
		ret = -EIO;
		goto err_cmdrsp_map;
	}

	card->cmd_bounce_vbase = dma_alloc_coherent(&card->dev->dev,
						    NXPWIFI_SIZE_OF_CMD_BUFFER,
						    &card->cmd_bounce_pa,
						    GFP_KERNEL);
	if (!card->cmd_bounce_vbase) {
		ret = -ENOMEM;
		goto err_bounce;
	}

	ret = nxpwifi_pcie_alloc_evtbd_ring(adapter);
	if (ret)
		goto err_evt;

	ret = nxpwifi_pcie_alloc_txbd_ring(adapter);
	if (ret)
		goto err_tx;

	ret = nxpwifi_pcie_alloc_rxbd_ring(adapter);
	if (ret)
		goto err_rx;

	return 0;

err_rx:
	nxpwifi_pcie_free_rxbd_ring(adapter);
err_tx:
	nxpwifi_pcie_free_txbd_ring(adapter);
err_evt:
	nxpwifi_pcie_free_evtbd_ring(adapter);
	dma_free_coherent(&card->dev->dev, NXPWIFI_SIZE_OF_CMD_BUFFER,
			  card->cmd_bounce_vbase, card->cmd_bounce_pa);
	card->cmd_bounce_vbase = NULL;
err_bounce:
	dma_unmap_single(&card->dev->dev, card->cmd_resp_buf_pa,
			 NXPWIFI_SIZE_OF_CMD_BUFFER, DMA_FROM_DEVICE);
err_cmdrsp_map:
	dev_kfree_skb_any(card->cmd_resp_buf);
	card->cmd_resp_buf = NULL;
	return ret;
}

static void nxpwifi_pcie_cleanup(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	timer_delete_sync(&card->tx_poll_timer);
	nxpwifi_pcie_disable_host_int(adapter);

	if (card->cmd_bounce_vbase) {
		dma_free_coherent(&card->dev->dev, NXPWIFI_SIZE_OF_CMD_BUFFER,
				  card->cmd_bounce_vbase, card->cmd_bounce_pa);
		card->cmd_bounce_vbase = NULL;
	}

	if (card->cmd_resp_buf) {
		dma_unmap_single(&card->dev->dev, card->cmd_resp_buf_pa,
				 NXPWIFI_SIZE_OF_CMD_BUFFER, DMA_FROM_DEVICE);
		dev_kfree_skb_any(card->cmd_resp_buf);
		card->cmd_resp_buf = NULL;
	}
	nxpwifi_pcie_free_rxbd_ring(adapter);
	nxpwifi_pcie_free_txbd_ring(adapter);
	nxpwifi_pcie_free_evtbd_ring(adapter);
}

static int nxpwifi_pcie_register_dev(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	adapter->tx_buf_size = NXPWIFI_TX_DATA_BUF_SIZE_4K;
	/* Signal driver ready to firmware */
	nxpwifi_pcie_write_reg(card, IW693_DRV_READY_REG,
			       IW693_DRV_READY_SIGNATURE);

	return 0;
}

static void nxpwifi_pcie_unregister_dev(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	nxpwifi_pcie_write_reg(card, IW693_DRV_READY_REG, 0);
}

/*
 * Deliver a command response that the firmware DMA-wrote into
 * cmd_resp_buf. The buffer starts with the 4-byte interface header
 * [u16 len][u16 type]; the core wants the payload behind it.
 */
static int nxpwifi_pcie_process_cmd_resp(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	struct sk_buff *skb;
	u16 resp_len, pkt_len;

	dma_sync_single_for_cpu(&card->dev->dev, card->cmd_resp_buf_pa,
				NXPWIFI_SIZE_OF_CMD_BUFFER, DMA_FROM_DEVICE);

	resp_len = get_unaligned_le16(card->cmd_resp_buf->data);
	if (resp_len < INTF_HEADER_LEN ||
	    resp_len > NXPWIFI_SIZE_OF_CMD_BUFFER) {
		nxpwifi_dbg(adapter, ERROR, "CMD resp: bad len %u\n", resp_len);
		return -EINVAL;
	}
	pkt_len = resp_len - INTF_HEADER_LEN;

	if (!adapter->curr_cmd) {
		if (adapter->ps_state == PS_STATE_SLEEP_CFM) {
			/*
			 * The core rewrites the response in place; work on a
			 * copy so the CPU never dirties the DMA buffer.
			 */
			memcpy(adapter->upld_buf,
			       card->cmd_resp_buf->data + INTF_HEADER_LEN,
			       min_t(u16, pkt_len, NXPWIFI_UPLD_SIZE));
			nxpwifi_process_sleep_confirm_resp(adapter,
							   adapter->upld_buf,
							   pkt_len);
			nxpwifi_pcie_write_reg(card, IW693_CPU_INT_EVENT,
					       IW693_CPU_INTR_SLEEP_CFM_DONE);
		}

		/* Give the buffer back to the device */
		dma_sync_single_for_device(&card->dev->dev,
					   card->cmd_resp_buf_pa,
					   NXPWIFI_SIZE_OF_CMD_BUFFER,
					   DMA_FROM_DEVICE);
		return 0;
	}

	skb = dev_alloc_skb(pkt_len);
	if (!skb)
		return -ENOMEM;
	skb_put_data(skb, card->cmd_resp_buf->data + INTF_HEADER_LEN, pkt_len);

	adapter->curr_cmd->resp_skb = skb;
	adapter->cmd_resp_received = true;

	/* Give the buffer back to the device for the next response */
	dma_sync_single_for_device(&card->dev->dev, card->cmd_resp_buf_pa,
				   NXPWIFI_SIZE_OF_CMD_BUFFER, DMA_FROM_DEVICE);
	nxpwifi_pcie_init_adma(adapter, NXPWIFI_ADMA_CMDRESP,
			       card->cmd_resp_buf_pa, false);

	return 0;
}

/*
 * Stage at most one event for the core. CH1 Q1 is a device->host ring: the
 * firmware's produce pointer is in the high bits of the shared pointer
 * register, our consume pointer is card->evtbd_rdptr. A new event exists
 * while the two differ. The slot to read is always our own pointer.
 */
static int nxpwifi_pcie_process_event_ready(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	u32 reg, fw_rdptr, rd_index;
	struct sk_buff *skb;
	u16 evt_len;

	reg = nxpwifi_pcie_read_reg(card, IW693_EVTBD_RDPTR);
	fw_rdptr = (reg >> ADMA_Q_RD_PTR_SHIFT) & ADMA_RW_PTR_WRAP_MASK;

	if ((card->evtbd_rdptr & ADMA_RW_PTR_WRAP_MASK) == fw_rdptr)
		return 0;

	rd_index = card->evtbd_rdptr & (NXPWIFI_PCIE_EVTBD_NUM - 1);
	skb = card->evt_buf_list[rd_index];
	if (!skb) {
		nxpwifi_dbg(adapter, ERROR,
			    "event ring: no buffer at idx %u\n", rd_index);
		return 0;
	}

	dma_unmap_single(&card->dev->dev,
			 le64_to_cpu(card->evtbd_ring_vbase[rd_index].paddr),
			 MAX_EVENT_SIZE, DMA_FROM_DEVICE);
	card->evt_buf_list[rd_index] = NULL;
	memset(&card->evtbd_ring_vbase[rd_index], 0,
	       sizeof(card->evtbd_ring_vbase[rd_index]));

	/* Event layout: [u16 len][u16 type][u32 event_cause][body] */
	evt_len = get_unaligned_le16(skb->data);
	if (evt_len <= INTF_HEADER_LEN || evt_len > MAX_EVENT_SIZE)
		evt_len = INTF_HEADER_LEN + NXPWIFI_EVENT_HEADER_LEN;

	skb_put(skb, evt_len);
	skb_pull(skb, INTF_HEADER_LEN);

	adapter->event_cause = get_unaligned_le32(skb->data);
	if (skb->len > NXPWIFI_EVENT_HEADER_LEN) {
		u32 body_len = min_t(u32, skb->len - NXPWIFI_EVENT_HEADER_LEN,
				     MAX_EVENT_SIZE);

		memcpy(adapter->event_body,
		       skb->data + NXPWIFI_EVENT_HEADER_LEN, body_len);
	}
	adapter->event_received = true;
	adapter->event_skb = skb;

	card->evtbd_rdptr = (card->evtbd_rdptr + 1) & ADMA_RW_PTR_WRAP_MASK;

	return 0;
}

/* True while the firmware has produced events we have not consumed yet */
static bool nxpwifi_pcie_evt_ring_pending(struct pcie_card *card)
{
	u32 reg = nxpwifi_pcie_read_reg(card, IW693_EVTBD_RDPTR);
	u32 fw_rdptr = (reg >> ADMA_Q_RD_PTR_SHIFT) & ADMA_RW_PTR_WRAP_MASK;

	return (card->evtbd_rdptr & ADMA_RW_PTR_WRAP_MASK) != fw_rdptr;
}

static u32 nxpwifi_pcie_get_max_msdu_cnt(struct pcie_card *card)
{
	if (card->txbd_pending < NXPWIFI_PCIE_TXBD_NUM)
		return NXPWIFI_PCIE_TXBD_NUM - card->txbd_pending;

	return 0;
}

static bool nxpwifi_pcie_is_tx_pending(struct pcie_card *card)
{
	return card->txbd_pending != 0;
}

/*
 * The ring is full when the write and read pointers point at the same slot
 * but differ in the rollover bit.
 */
static bool nxpwifi_pcie_txbd_not_full(struct pcie_card *card)
{
	u32 mask = NXPWIFI_PCIE_TXBD_NUM - 1;
	u32 rollover = NXPWIFI_PCIE_TXBD_NUM;

	return !(((card->txbd_wrptr & mask) == (card->txbd_rdptr & mask)) &&
		 ((card->txbd_wrptr & rollover) !=
		  (card->txbd_rdptr & rollover)));
}

/* True while the firmware read pointer is ahead of what we reclaimed */
static bool nxpwifi_pcie_tx_has_done_buffers(struct pcie_card *card, u32 rdptr)
{
	return (card->txbd_rdptr & ADMA_RW_PTR_WRAP_MASK) !=
	       (rdptr & ADMA_RW_PTR_WRAP_MASK);
}

/* First descriptor in [index, wrindx) that carries EOP, else @wrindx */
static u32 nxpwifi_pcie_get_adma_desc_with_eop(struct pcie_card *card,
					       u32 index, u32 wrindx)
{
	for (; index != wrindx;
	     index = (index + 1) & (NXPWIFI_PCIE_TXBD_NUM - 1))
		if (le16_to_cpu(card->txbd_ring_vbase[index].flags) &
		    NXPWIFI_ADMA_BD_FLAG_EOP)
			return index;

	return wrindx;
}

/*
 * When the ring is more than a quarter full, request an interrupt on one
 * pending EOP descriptor in the middle of the queued ones and drop the
 * request from the previously chosen one. The descriptor being queued is
 * not touched.
 */
static void nxpwifi_pcie_get_adma_buf_flag_sliding(struct pcie_card *card,
						   u32 wrindx)
{
	const u32 num_tx_buffs = NXPWIFI_PCIE_TXBD_NUM;
	const u32 pending_threshold = num_tx_buffs / 4;
	const u32 mid = (wrindx - card->txbd_pending / 2) & (num_tx_buffs - 1);
	const u32 mid_idx = nxpwifi_pcie_get_adma_desc_with_eop(card, mid,
								wrindx);
	u32 last = card->last_write_index_with_irq;

	if (mid_idx == wrindx || card->txbd_pending <= pending_threshold ||
	    last == mid_idx)
		return;

	card->txbd_ring_vbase[mid_idx].flags |=
		cpu_to_le16(NXPWIFI_ADMA_BD_FLAG_INT_EN);

	if (last != NXPWIFI_ADMA_INVALID_IDX) {
		u16 flags = le16_to_cpu(card->txbd_ring_vbase[last].flags);

		card->txbd_ring_vbase[last].flags =
			cpu_to_le16(flags & ~NXPWIFI_ADMA_BD_FLAG_INT_EN);
	}

	card->last_write_index_with_irq = mid_idx;
}

/*
 * Reclaim transmitted frames: read the TX read pointer the firmware wrote
 * (high bits of the shared pointer register) and free every descriptor up
 * to it. Only called from the main work context, so no locking is needed.
 */
static void nxpwifi_pcie_send_data_complete(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	u32 rdptr, idx, done = 0;
	struct sk_buff *skb;

	if (!nxpwifi_pcie_is_tx_pending(card))
		return;

	rdptr = nxpwifi_pcie_read_reg(card, IW693_TXBD_RDPTR) >>
		ADMA_Q_RD_PTR_SHIFT;

	while (nxpwifi_pcie_tx_has_done_buffers(card, rdptr)) {
		idx = card->txbd_rdptr & (NXPWIFI_PCIE_TXBD_NUM - 1);
		skb = card->tx_buf_list[idx];
		if (skb) {
			__le64 paddr = card->txbd_ring_vbase[idx].paddr;

			dma_unmap_single(&card->dev->dev, le64_to_cpu(paddr),
					 skb->len, DMA_TO_DEVICE);
			nxpwifi_write_data_complete(adapter, skb, 0, 0);
			done++;
		}
		card->tx_buf_list[idx] = NULL;
		memset(&card->txbd_ring_vbase[idx], 0,
		       sizeof(card->txbd_ring_vbase[idx]));
		card->txbd_rdptr = (card->txbd_rdptr + 1) &
				   ADMA_RW_PTR_WRAP_MASK;
	}

	card->txbd_pending -= done;
	if (done)
		adapter->data_sent = nxpwifi_pcie_get_max_msdu_cnt(card) < 2;
}

static bool nxpwifi_pcie_rx_has_pending_buffers(struct pcie_card *card,
						u32 rdptr)
{
	return (card->rxbd_rdptr & ADMA_RW_PTR_WRAP_MASK) !=
	       (rdptr & ADMA_RW_PTR_WRAP_MASK);
}

/*
 * Advance the RX ring and publish the write pointer, which tells the
 * firmware that one more descriptor is available to it.
 */
static void nxpwifi_pcie_rx_ring_move_rdwrptr(struct pcie_card *card)
{
	card->rxbd_rdptr = (card->rxbd_rdptr + 1) & ADMA_RW_PTR_WRAP_MASK;
	card->rxbd_wrptr = (card->rxbd_wrptr + 1) & ADMA_RW_PTR_WRAP_MASK;

	nxpwifi_pcie_write_reg(card, IW693_RXBD_WRPTR, card->rxbd_wrptr);
}

/*
 * Detach every filled RX buffer, pass it to the core and attach a fresh
 * buffer in its place. The buffer layout is [u16 len][u16 type][RxPD ...]
 * where len includes the 4-byte interface header. If no replacement buffer
 * can be had, the frame is dropped and its buffer is reused, so the ring
 * never loses a descriptor.
 */
static void nxpwifi_pcie_process_recv_data(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	struct sk_buff *skb, *new_skb;
	u32 fw_rdptr, rd_index;
	u16 rx_len, rx_type;
	__le64 paddr;

	/* Frames left in the ring are read after the wakeup */
	if (nxpwifi_pcie_fw_asleep(adapter))
		return;

	fw_rdptr = nxpwifi_pcie_read_reg(card, IW693_RXBD_RDPTR) >>
		   ADMA_Q_RD_PTR_SHIFT;

	while (nxpwifi_pcie_rx_has_pending_buffers(card, fw_rdptr)) {
		if (atomic_read(&adapter->rx_pending) > HIGH_RX_PENDING) {
			/*
			 * Let the rx work drain; it re-queues main_work. The
			 * frames left in the ring get no new interrupt, so arm
			 * the poll timer to make main_work read the ring again.
			 */
			adapter->delay_main_work = true;
			mod_timer(&card->tx_poll_timer, jiffies + 1);
			break;
		}

		rd_index = card->rxbd_rdptr & (NXPWIFI_PCIE_RXBD_NUM - 1);
		skb = card->rx_buf_list[rd_index];
		if (!skb) {
			nxpwifi_dbg(adapter, ERROR,
				    "RECV DATA: no buffer at idx %u\n",
				    rd_index);
			if (nxpwifi_pcie_rx_ring_attach(adapter, rd_index))
				break;
			nxpwifi_pcie_rx_ring_move_rdwrptr(card);
			goto next;
		}

		paddr = card->rxbd_ring_vbase[rd_index].paddr;
		dma_unmap_single(&card->dev->dev, le64_to_cpu(paddr),
				 NXPWIFI_RX_DATA_BUF_SIZE, DMA_FROM_DEVICE);
		card->rx_buf_list[rd_index] = NULL;

		rx_len = get_unaligned_le16(skb->data);
		rx_type = get_unaligned_le16(skb->data + 2);

		if (rx_len <= INTF_HEADER_LEN ||
		    rx_len > NXPWIFI_RX_DATA_BUF_SIZE ||
		    rx_type != NXPWIFI_TYPE_DATA) {
			nxpwifi_dbg(adapter, ERROR,
				    "RECV DATA: drop len=%u type=%u\n",
				    rx_len, rx_type);
			goto recycle;
		}

		new_skb = nxpwifi_alloc_dma_align_buf(NXPWIFI_RX_DATA_BUF_SIZE,
						      GFP_ATOMIC);
		if (!new_skb) {
			nxpwifi_dbg(adapter, ERROR,
				    "RECV DATA: no memory, dropping frame\n");
			goto recycle;
		}

		skb_put(skb, rx_len);
		skb_pull(skb, INTF_HEADER_LEN);

		if (adapter->rx_work_enabled) {
			skb_queue_tail(&adapter->rx_data_q, skb);
			adapter->data_received = true;
			atomic_inc(&adapter->rx_pending);
		} else {
			nxpwifi_handle_rx_packet(adapter, skb);
		}
		skb = new_skb;

recycle:
		/* @skb is the buffer to give back: reset it and map it again */
		skb_trim(skb, 0);
		if (nxpwifi_pcie_rx_ring_attach_skb(adapter, rd_index, skb)) {
			dev_kfree_skb_any(skb);
			nxpwifi_dbg(adapter, ERROR,
				    "RECV DATA: remap failed idx %u\n",
				    rd_index);
			break;
		}
		nxpwifi_pcie_rx_ring_move_rdwrptr(card);
next:
		fw_rdptr = nxpwifi_pcie_read_reg(card, IW693_RXBD_RDPTR) >>
			   ADMA_Q_RD_PTR_SHIFT;
	}
}

static int nxpwifi_pcie_process_int_status(struct nxpwifi_adapter *adapter,
					   u8 istat)
{
	struct pcie_card *card = adapter->card;
	u32 status;
	int loops = 0;

	/*
	 * Re-read HOST_INT_STATUS after each pass so that an interrupt raised
	 * while we are servicing the current one (e.g. a command response)
	 * is not lost.
	 */
	for (;;) {
		status = nxpwifi_pcie_read_reg(card, IW693_HOST_INT_STATUS);
		if (!status || status == 0xffffffff)
			break;
		if (!(status & IW693_HOST_INTR_MASK))
			break;

		/* Write-to-clear: write back the complement of what we saw */
		nxpwifi_pcie_write_reg(card, IW693_HOST_INT_STATUS, ~status);

		/*
		 * The TX-done interrupt (DNLD_DONE) is bypassed by the
		 * firmware on the host->device channel and never fires, so it
		 * is not handled here.
		 */

		/*
		 * A VDLL block gets only this CMD_DNLD interrupt and no
		 * response, so it also completes the transfer.
		 */
		if ((status & IW693_HOST_INTR_CMD_DNLD) && card->vdll_pending) {
			card->vdll_pending = false;
			adapter->cmd_sent = false;
		}

		if (status & IW693_HOST_INTR_UPLD_RDY)
			nxpwifi_pcie_process_recv_data(adapter);

		if ((status & IW693_HOST_INTR_EVENT_RDY) ||
		    nxpwifi_pcie_evt_ring_pending(card))
			nxpwifi_pcie_process_event_ready(adapter);

		if (status & IW693_HOST_INTR_CMD_DONE) {
			nxpwifi_pcie_process_cmd_resp(adapter);

			/*
			 * That was the sleep-confirm response: the firmware
			 * goes to sleep now, so do not read the status again.
			 */
			if (nxpwifi_pcie_fw_asleep(adapter))
				return 0;
		}

		if (++loops > 64) {
			nxpwifi_dbg(adapter, ERROR,
				    "too many interrupt passes, status=0x%08x\n",
				    status);
			break;
		}
	}

	/*
	 * The ring polls below read device registers. Skip them while the
	 * firmware sleeps; anything left is picked up after it wakes up.
	 */
	if (nxpwifi_pcie_fw_asleep(adapter))
		return 0;

	/*
	 * The event bit in HOST_INT_STATUS is only a hint. Check the ring
	 * itself as well, so that an event the firmware queued without an
	 * interrupt is still picked up on the next pass of the main work.
	 */
	if (!adapter->event_received && nxpwifi_pcie_evt_ring_pending(card))
		nxpwifi_pcie_process_event_ready(adapter);

	/*
	 * Same for RX: when the RX path was paused (too many frames waiting
	 * for the rx work) the UPLD_RDY bit has already been cleared, and once
	 * the ring is full the firmware raises no new interrupt. Read the ring
	 * pointer directly so that the frames left in it are picked up.
	 * process_recv_data() pauses again by itself if still too busy.
	 */
	nxpwifi_pcie_process_recv_data(adapter);

	/* No TX-done interrupt: poll for completion while frames are queued */
	if (nxpwifi_pcie_is_tx_pending(card)) {
		nxpwifi_pcie_send_data_complete(adapter);
		if (nxpwifi_pcie_is_tx_pending(card))
			mod_timer(&card->tx_poll_timer, jiffies + 1);
	}

	return 0;
}

static irqreturn_t nxpwifi_pcie_interrupt(int irq, void *context)
{
	struct pci_dev *pdev = context;
	struct pcie_card *card = pci_get_drvdata(pdev);
	struct nxpwifi_adapter *adapter;
	u32 status;

	if (!card || !card->adapter)
		return IRQ_NONE;

	adapter = card->adapter;

	status = nxpwifi_pcie_read_reg(card, IW693_HOST_INT_STATUS);
	if (!status || status == 0xffffffff)
		return IRQ_NONE;

	/* Any interrupt from a sleeping device means it is awake again */
	if (!adapter->pps_uapsd_mode && adapter->ps_state == PS_STATE_SLEEP)
		adapter->ps_state = PS_STATE_AWAKE;

	/*
	 * The condition is cleared by the write-to-clear in
	 * process_int_status(), so nothing is masked here.
	 */
	spin_lock(&adapter->int_lock);
	adapter->int_status = 1;
	spin_unlock(&adapter->int_lock);

	nxpwifi_queue_work(adapter, &adapter->main_work);

	return IRQ_HANDLED;
}

/*
 * Send a command or a VDLL block. Both use the bootrom-style handshake
 * (buffer address in scratch0/1, length in scratch2, doorbell) with the
 * command copied into a coherent bounce buffer. The response comes back
 * through the command-response channel.
 */
static int nxpwifi_pcie_send_cmd(struct nxpwifi_adapter *adapter, u8 type,
				 struct sk_buff *skb)
{
	struct pcie_card *card = adapter->card;

	if (skb->len > NXPWIFI_SIZE_OF_CMD_BUFFER)
		return -EINVAL;

	put_unaligned_le16(skb->len, skb->data);
	put_unaligned_le16(type, skb->data + 2);
	memcpy(card->cmd_bounce_vbase, skb->data, skb->len);

	if (type == NXPWIFI_TYPE_VDLL) {
		/*
		 * No command response will follow, so the core does not mark
		 * the command as sent. Do it here; process_int_status()
		 * clears it again on CMD_DNLD.
		 *
		 * The command-response channel must not be touched: the
		 * firmware may be holding a suspended command whose response
		 * buffer is already armed while it waits for this block, and
		 * re-arming it would lose that response.
		 */
		adapter->cmd_sent = true;
		card->vdll_pending = true;
	} else {
		nxpwifi_pcie_init_adma(adapter, NXPWIFI_ADMA_CMDRESP,
				       card->cmd_resp_buf_pa, false);
	}

	nxpwifi_pcie_write_reg(card, IW693_SCRATCH_0_REG,
			       lower_32_bits(card->cmd_bounce_pa));
	nxpwifi_pcie_write_reg(card, IW693_SCRATCH_1_REG,
			       upper_32_bits(card->cmd_bounce_pa));
	nxpwifi_pcie_write_reg(card, IW693_SCRATCH_2_REG, skb->len);
	nxpwifi_pcie_write_reg(card, IW693_CPU_INT_EVENT,
			       IW693_CPU_INTR_DOOR_BELL);

	return 0;
}

/*
 * Queue one data frame on the TX ring. The frame becomes owned by the ring
 * and is released from nxpwifi_pcie_send_data_complete(), hence
 * -EINPROGRESS: returning 0 would make the core free the skb while the
 * firmware is still reading it.
 */
static int nxpwifi_pcie_send_data(struct nxpwifi_adapter *adapter,
				  struct sk_buff *skb)
{
	struct pcie_card *card = adapter->card;
	struct nxpwifi_pcie_buf_desc *bd;
	dma_addr_t pa;
	u32 wrptr;

	/* Reclaim anything the firmware has already consumed */
	nxpwifi_pcie_send_data_complete(adapter);

	if (!nxpwifi_pcie_txbd_not_full(card)) {
		adapter->data_sent = true;
		nxpwifi_dbg(adapter, ERROR,
			    "TX ring full: rd %#x wr %#x pending %u\n",
			    card->txbd_rdptr, card->txbd_wrptr,
			    card->txbd_pending);
		return -EBUSY;
	}

	adapter->data_sent = true;

	put_unaligned_le16(skb->len, skb->data);
	put_unaligned_le16(NXPWIFI_TYPE_DATA, skb->data + 2);

	pa = dma_map_single(&card->dev->dev, skb->data, skb->len,
			    DMA_TO_DEVICE);
	if (dma_mapping_error(&card->dev->dev, pa)) {
		adapter->data_sent = false;
		return -EIO;
	}

	wrptr = card->txbd_wrptr & (NXPWIFI_PCIE_TXBD_NUM - 1);
	bd = &card->txbd_ring_vbase[wrptr];
	card->tx_buf_list[wrptr] = skb;

	bd->paddr = cpu_to_le64(pa);
	bd->len = cpu_to_le16(skb->len);
	bd->flags = 0;
	nxpwifi_pcie_get_adma_buf_flag_sliding(card, wrptr);
	bd->flags |= cpu_to_le16(NXPWIFI_ADMA_BD_FLAG_SOP |
				 NXPWIFI_ADMA_BD_FLAG_EOP |
				 NXPWIFI_ADMA_BD_FLAG_SRC_HOST);
	bd->pkt_size = bd->len;

	card->txbd_wrptr = (card->txbd_wrptr + 1) & ADMA_RW_PTR_WRAP_MASK;
	card->txbd_pending++;

	nxpwifi_pcie_write_reg(card, IW693_TXBD_WRPTR, card->txbd_wrptr);

	/* Stop the stack when fewer than two descriptors are left */
	if (nxpwifi_pcie_txbd_not_full(card)) {
		if (nxpwifi_pcie_get_max_msdu_cnt(card) < 2) {
			adapter->data_sent = true;
			nxpwifi_pcie_send_data_complete(adapter);
		} else {
			adapter->data_sent = false;
		}
	} else {
		nxpwifi_pcie_send_data_complete(adapter);
	}

	if (nxpwifi_pcie_is_tx_pending(card))
		mod_timer(&card->tx_poll_timer, jiffies + 1);

	return -EINPROGRESS;
}

static int nxpwifi_pcie_host_to_card(struct nxpwifi_adapter *adapter,
				     u8 type, struct sk_buff *skb,
				     struct nxpwifi_tx_param *tx_param)
{
	if (type == NXPWIFI_TYPE_CMD || type == NXPWIFI_TYPE_VDLL)
		return nxpwifi_pcie_send_cmd(adapter, type, skb);

	return nxpwifi_pcie_send_data(adapter, skb);
}

static int nxpwifi_pcie_wakeup(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	/* A register read wakes the device up */
	nxpwifi_pcie_read_reg(card, IW693_DEV_ID_REG);

	return 0;
}

static int nxpwifi_pcie_wakeup_complete(struct nxpwifi_adapter *adapter)
{
	return 0;
}

static int nxpwifi_pcie_cmdrsp_complete(struct nxpwifi_adapter *adapter,
					struct sk_buff *skb)
{
	dev_kfree_skb_any(skb);

	return 0;
}

static int nxpwifi_pcie_event_complete(struct nxpwifi_adapter *adapter,
				       struct sk_buff *skb)
{
	struct pcie_card *card = adapter->card;
	bool rearmed = false;
	int i, ret;

	dev_kfree_skb_any(skb);

	/*
	 * Give every consumed slot a fresh buffer. Each one advances the host
	 * write pointer, which is published in the low bits of the shared
	 * pointer register (the firmware owns the high bits).
	 */
	for (i = 0; i < NXPWIFI_PCIE_EVTBD_NUM; i++) {
		if (card->evt_buf_list[i])
			continue;

		ret = nxpwifi_pcie_evt_ring_attach(adapter, i);
		if (ret)
			return ret;

		card->evtbd_wrptr = (card->evtbd_wrptr + 1) &
				    ADMA_RW_PTR_WRAP_MASK;
		rearmed = true;
	}

	if (rearmed) {
		u32 reg = nxpwifi_pcie_read_reg(card, IW693_EVTBD_RDPTR);

		reg &= ~ADMA_RW_PTR_WRAP_MASK;
		reg |= card->evtbd_wrptr & ADMA_RW_PTR_WRAP_MASK;
		nxpwifi_pcie_write_reg(card, IW693_EVTBD_WRPTR, reg);
	}

	/*
	 * The firmware can queue events (VDLL requests in particular) faster
	 * than it raises interrupts. If more are pending, run the main work
	 * again to stage the next one.
	 */
	if (nxpwifi_pcie_evt_ring_pending(card)) {
		spin_lock(&adapter->int_lock);
		adapter->int_status = 1;
		spin_unlock(&adapter->int_lock);
		nxpwifi_queue_work(adapter, &adapter->main_work);
	}

	return 0;
}

static void nxpwifi_pcie_card_reset(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	nxpwifi_dbg(adapter, MSG, "resetting card via scratch13\n");
	nxpwifi_pcie_write_reg(card, IW693_FW_RESET_REG, IW693_FW_RESET_VAL);
}

static int nxpwifi_pcie_reg_dump(struct nxpwifi_adapter *adapter, char *buf)
{
	struct pcie_card *card = adapter->card;
	static const u32 scratch_regs[] = {
		IW693_SCRATCH_0_REG, IW693_SCRATCH_1_REG,
		IW693_SCRATCH_2_REG, IW693_SCRATCH_3_REG,
		IW693_SCRATCH_6_REG, IW693_SCRATCH_7_REG,
		IW693_SCRATCH_8_REG, IW693_SCRATCH_11_REG,
		IW693_SCRATCH_12_REG, IW693_SCRATCH_13_REG,
	};
	char *p = buf;
	int i;

	if (!buf)
		return 0;

	p += sprintf(p, "IW693 PCIe register dump:\n");
	for (i = 0; i < ARRAY_SIZE(scratch_regs); i++)
		p += sprintf(p, "  [0x%04x] = 0x%08x\n", scratch_regs[i],
			     nxpwifi_pcie_read_reg(card, scratch_regs[i]));
	p += sprintf(p, "  HOST_INT_STATUS [0x%04x] = 0x%08x\n",
		     IW693_HOST_INT_STATUS,
		     nxpwifi_pcie_read_reg(card, IW693_HOST_INT_STATUS));

	return p - buf;
}

static void nxpwifi_pcie_up_dev(struct nxpwifi_adapter *adapter)
{
	nxpwifi_pcie_enable_host_int(adapter);
}

/*
 * Fill the HOST_CMD_PCIE_ADMA_INIT parameters. The core calls this just
 * before it sends the command. The ADMA channels are programmed here
 * because the firmware latches the ring configuration while it processes
 * the command: programming them after the response is too late and the
 * firmware never delivers any event.
 */
static void
nxpwifi_pcie_adma_init_params(struct nxpwifi_adapter *adapter,
			      struct host_cmd_ds_pcie_adma_init *p)
{
	p->tx_ring_size = cpu_to_le16(NXPWIFI_PCIE_TXBD_NUM);
	p->rx_ring_size = cpu_to_le16(NXPWIFI_PCIE_RXBD_NUM);
	p->evt_ring_size = cpu_to_le16(NXPWIFI_PCIE_EVTBD_NUM);
	p->int_mode = 1;	/* MSI */
	p->reserved = 0;

	nxpwifi_pcie_init_adma_rings(adapter);
}

/*
 * Called once the firmware has processed PCIE_ADMA_INIT: publish the write
 * pointers of the device->host rings.
 */
static void nxpwifi_pcie_init_fw(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	nxpwifi_pcie_write_reg(card, IW693_RXBD_WRPTR, card->rxbd_wrptr);
	nxpwifi_pcie_write_reg(card, IW693_EVTBD_WRPTR, card->evtbd_wrptr);
}

static struct nxpwifi_if_ops pcie_ops = {
	.init_if		= nxpwifi_pcie_init,
	.cleanup_if		= nxpwifi_pcie_cleanup,
	.check_fw_status	= nxpwifi_pcie_check_fw_status,
	.check_winner_status	= nxpwifi_pcie_check_winner_status,
	.prog_fw		= nxpwifi_pcie_prog_fw,
	.register_dev		= nxpwifi_pcie_register_dev,
	.unregister_dev		= nxpwifi_pcie_unregister_dev,
	.enable_int		= nxpwifi_pcie_enable_host_int,
	.disable_int		= nxpwifi_pcie_disable_host_int,
	.process_int_status	= nxpwifi_pcie_process_int_status,
	.host_to_card		= nxpwifi_pcie_host_to_card,
	.wakeup			= nxpwifi_pcie_wakeup,
	.wakeup_complete	= nxpwifi_pcie_wakeup_complete,
	.cmdrsp_complete	= nxpwifi_pcie_cmdrsp_complete,
	.event_complete		= nxpwifi_pcie_event_complete,
	.card_reset		= nxpwifi_pcie_card_reset,
	.reg_dump		= nxpwifi_pcie_reg_dump,
	.up_dev			= nxpwifi_pcie_up_dev,
	.init_fw		= nxpwifi_pcie_init_fw,
	.pcie_adma_init_params	= nxpwifi_pcie_adma_init_params,
};

static int nxpwifi_pcie_probe(struct pci_dev *pdev,
			      const struct pci_device_id *ent)
{
	struct pcie_card *card;
	int ret;

	card = devm_kzalloc(&pdev->dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	init_completion(&card->fw_done);
	card->dev = pdev;

	/*
	 * Both functions are Wi-Fi MACs sharing one firmware image. FN0
	 * downloads it; FN1 attaches to the image that FN0 loaded.
	 */
	switch (pdev->device) {
	case PCIE_DEVICE_ID_IW693_FN0:
		card->second_mac = false;
		break;
	case PCIE_DEVICE_ID_IW693_FN1:
		card->second_mac = true;
		break;
	default:
		return -ENODEV;
	}

	ret = pci_enable_device(pdev);
	if (ret)
		return ret;

	pci_set_master(pdev);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(64));
	if (ret) {
		ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
		if (ret) {
			dev_err(&pdev->dev, "no usable DMA config\n");
			goto err_disable;
		}
	}

	ret = pci_request_regions(pdev, "nxpwifi_pcie");
	if (ret)
		goto err_disable;

	card->pci_mmap1 = pci_iomap(pdev, 2, 0);
	if (!card->pci_mmap1) {
		dev_err(&pdev->dev, "failed to map BAR2\n");
		ret = -ENOMEM;
		goto err_release;
	}

	pci_set_drvdata(pdev, card);

	ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI);
	if (ret < 0) {
		dev_err(&pdev->dev, "failed to allocate MSI vector\n");
		goto err_unmap;
	}

	ret = request_irq(pci_irq_vector(pdev, 0), nxpwifi_pcie_interrupt,
			  0, "nxpwifi_pcie", pdev);
	if (ret) {
		dev_err(&pdev->dev, "failed to request IRQ\n");
		goto err_free_vectors;
	}

	ret = nxpwifi_add_card(card, &card->fw_done, &pcie_ops,
			       NXPWIFI_PCIE, &pdev->dev);
	if (ret) {
		dev_err(&pdev->dev, "add card failed\n");
		goto err_irq;
	}

	return 0;

err_irq:
	free_irq(pci_irq_vector(pdev, 0), pdev);
err_free_vectors:
	pci_free_irq_vectors(pdev);
err_unmap:
	pci_iounmap(pdev, card->pci_mmap1);
err_release:
	pci_release_regions(pdev);
err_disable:
	pci_disable_device(pdev);
	return ret;
}

static void nxpwifi_pcie_remove(struct pci_dev *pdev)
{
	struct pcie_card *card = pci_get_drvdata(pdev);

	if (!card)
		return;

	if (card->adapter)
		nxpwifi_remove_card(card->adapter);

	free_irq(pci_irq_vector(pdev, 0), pdev);
	pci_free_irq_vectors(pdev);
	pci_iounmap(pdev, card->pci_mmap1);
	pci_release_regions(pdev);
	pci_disable_device(pdev);
}

static void nxpwifi_pcie_shutdown(struct pci_dev *pdev)
{
	nxpwifi_pcie_remove(pdev);
}

/* The other function of the chip, with a reference held */
static struct pci_dev *nxpwifi_pcie_get_sibling(struct pcie_card *card)
{
	struct pci_dev *pdev = card->dev;

	return pci_get_slot(pdev->bus,
			    PCI_DEVFN(PCI_SLOT(pdev->devfn),
				      card->second_mac ? 0 : 1));
}

/*
 * Both functions share one firmware image. Keep it in host sleep when
 * either of them may wake the system.
 */
static bool nxpwifi_pcie_may_wakeup(struct pcie_card *card)
{
	struct pci_dev *sibling;
	bool wake = device_may_wakeup(&card->dev->dev);

	sibling = nxpwifi_pcie_get_sibling(card);
	if (sibling) {
		wake |= device_may_wakeup(&sibling->dev);
		pci_dev_put(sibling);
	}

	return wake;
}

/*
 * The firmware starts its ring pointers at zero when it is initialised
 * again, so start over with fresh rings as well.
 */
static int nxpwifi_pcie_reset_rings(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;
	int ret;

	timer_delete_sync(&card->tx_poll_timer);
	card->vdll_pending = false;

	nxpwifi_pcie_free_rxbd_ring(adapter);
	nxpwifi_pcie_free_txbd_ring(adapter);
	nxpwifi_pcie_free_evtbd_ring(adapter);

	ret = nxpwifi_pcie_alloc_evtbd_ring(adapter);
	if (!ret)
		ret = nxpwifi_pcie_alloc_txbd_ring(adapter);
	if (!ret)
		ret = nxpwifi_pcie_alloc_rxbd_ring(adapter);

	return ret;
}

/*
 * When the device may wake the system, put the firmware into host sleep
 * before the system suspends. The PCI core handles the rest: it saves
 * config space, moves the function to a low-power state and arms PME
 * (WAKE#), which cfg80211 controls through set_wakeup().
 *
 * Otherwise the platform is free to remove power from the slot. Stop the
 * adapter and bring it up again on resume, downloading the firmware if it
 * was lost.
 */
static int nxpwifi_pcie_suspend(struct device *dev)
{
	struct pcie_card *card = dev_get_drvdata(dev);
	struct nxpwifi_adapter *adapter;

	/* Might still be loading firmware */
	wait_for_completion(&card->fw_done);

	adapter = card->adapter;
	if (!adapter) {
		dev_warn(dev, "suspend: adapter not ready\n");
		return 0;
	}

	if (!nxpwifi_pcie_may_wakeup(card)) {
		nxpwifi_power_down(adapter);
		nxpwifi_pcie_unregister_dev(adapter);
		card->pm_down = true;
		return 0;
	}

	if (!nxpwifi_enable_hs(adapter)) {
		nxpwifi_dbg(adapter, ERROR,
			    "suspend: enable host sleep failed\n");
		clear_bit(NXPWIFI_IS_HS_ENABLING, &adapter->work_flags);
		return -ETIMEDOUT;
	}

	flush_workqueue(adapter->workqueue);

	/*
	 * The interrupt of the sleep-confirm response can be handled after
	 * host sleep got activated and then cancels it again. Suspending
	 * without host sleep leaves the device inaccessible on resume, so
	 * put the firmware back into a known state and fail this attempt.
	 */
	if (!adapter->hs_activated) {
		nxpwifi_dbg(adapter, ERROR,
			    "suspend: host sleep cancelled, aborting\n");
		clear_bit(NXPWIFI_IS_HS_ENABLING, &adapter->work_flags);
		nxpwifi_cancel_hs(nxpwifi_get_priv(adapter,
						   NXPWIFI_BSS_ROLE_STA),
				  NXPWIFI_SYNC_CMD);
		return -EBUSY;
	}

	set_bit(NXPWIFI_IS_SUSPENDED, &adapter->work_flags);
	clear_bit(NXPWIFI_IS_HS_ENABLING, &adapter->work_flags);

	return 0;
}

static int nxpwifi_pcie_resume(struct device *dev)
{
	struct pcie_card *card = dev_get_drvdata(dev);
	struct nxpwifi_adapter *adapter = card->adapter;
	struct pci_dev *sibling;
	int ret;

	if (!adapter)
		return 0;

	if (card->pm_down) {
		card->pm_down = false;

		/* FN1 attaches to the firmware that FN0 downloads */
		if (card->second_mac) {
			sibling = nxpwifi_pcie_get_sibling(card);
			if (sibling) {
				device_pm_wait_for_dev(dev, &sibling->dev);
				pci_dev_put(sibling);
			}
		}

		ret = nxpwifi_pcie_reset_rings(adapter);
		if (!ret) {
			nxpwifi_pcie_register_dev(adapter);
			ret = nxpwifi_power_up(adapter);
		}
		if (ret)
			dev_err(dev, "resume: power up failed: %d\n", ret);
		return ret;
	}

	if (!test_bit(NXPWIFI_IS_SUSPENDED, &adapter->work_flags))
		return 0;

	clear_bit(NXPWIFI_IS_SUSPENDED, &adapter->work_flags);

	nxpwifi_cancel_hs(nxpwifi_get_priv(adapter, NXPWIFI_BSS_ROLE_STA),
			  NXPWIFI_SYNC_CMD);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(nxpwifi_pcie_pm_ops, nxpwifi_pcie_suspend,
				nxpwifi_pcie_resume);

static struct pci_driver nxpwifi_pcie_driver = {
	.name		= "nxpwifi_pcie",
	.id_table	= nxpwifi_pcie_id_tbl,
	.probe		= nxpwifi_pcie_probe,
	.remove		= nxpwifi_pcie_remove,
	.shutdown	= nxpwifi_pcie_shutdown,
	.driver.pm	= pm_sleep_ptr(&nxpwifi_pcie_pm_ops),
};

module_pci_driver(nxpwifi_pcie_driver);

MODULE_AUTHOR("NXP International Ltd.");
MODULE_DESCRIPTION("NXP WiFi PCIe Driver version " PCIE_VERSION);
MODULE_VERSION(PCIE_VERSION);
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(IW693_PCIE_WLAN_FW_NAME);
