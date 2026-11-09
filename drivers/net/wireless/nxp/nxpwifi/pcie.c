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

static int nxpwifi_pcie_init(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

	adapter->dev = &card->dev->dev;
	adapter->second_mac = card->second_mac;
	card->adapter = adapter;
	strscpy(adapter->fw_name, IW693_PCIE_WLAN_FW_NAME,
		sizeof(adapter->fw_name));

	return 0;
}

static void nxpwifi_pcie_cleanup(struct nxpwifi_adapter *adapter)
{
	nxpwifi_pcie_disable_host_int(adapter);
}

static int nxpwifi_pcie_register_dev(struct nxpwifi_adapter *adapter)
{
	struct pcie_card *card = adapter->card;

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

		if (++loops > 64) {
			nxpwifi_dbg(adapter, ERROR,
				    "too many interrupt passes, status=0x%08x\n",
				    status);
			break;
		}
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

static int nxpwifi_pcie_host_to_card(struct nxpwifi_adapter *adapter,
				     u8 type, struct sk_buff *skb,
				     struct nxpwifi_tx_param *tx_param)
{
	return -EOPNOTSUPP;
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
	dev_kfree_skb_any(skb);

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

static struct pci_driver nxpwifi_pcie_driver = {
	.name		= "nxpwifi_pcie",
	.id_table	= nxpwifi_pcie_id_tbl,
	.probe		= nxpwifi_pcie_probe,
	.remove		= nxpwifi_pcie_remove,
	.shutdown	= nxpwifi_pcie_shutdown,
};

module_pci_driver(nxpwifi_pcie_driver);

MODULE_AUTHOR("NXP International Ltd.");
MODULE_DESCRIPTION("NXP WiFi PCIe Driver version " PCIE_VERSION);
MODULE_VERSION(PCIE_VERSION);
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(IW693_PCIE_WLAN_FW_NAME);
