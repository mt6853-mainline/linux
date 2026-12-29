// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2018 MediaTek Inc.

/*
 * Bluetooth support for MediaTek serial devices
 *
 * Author: Sean Wang <sean.wang@mediatek.com>
 *
 */

#include <linux/unaligned.h>
#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/soc/mediatek/mtk-stp.h>
#include <linux/usb.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "hci_uart.h"
#include "btmtk.h"

#define VERSION "0.2"

#define MTK_STP_TLR_SIZE	2

#define BTMTKUART_TX_STATE_ACTIVE	1
#define BTMTKUART_TX_STATE_WAKEUP	2
#define BTMTKUART_TX_WAIT_VND_EVT	3
#define BTMTKUART_REQUIRED_WAKEUP	4

#define BTMTKUART_FLAG_STANDALONE_HW	 BIT(0)

struct mtk_stp_hdr {
	u8	prefix;
	__be16	dlen;
	u8	cs;
} __packed;

struct btmtkuart_data {
	unsigned int flags;
	const char *fwname;
};

/*
 * The vendor STP layer protects full-set frames with CRC-16/MODBUS
 * (osal_crc16(): initial value 0, reflected polynomial 0xa001).
 */
static u16 btmtkuart_stp_crc(const u8 *data, size_t len)
{
	u16 crc = 0;

	while (len--) {
		crc ^= *data++;
		for (int bit = 0; bit < 8; bit++)
			crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
	}

	return crc;
}

enum mtk_stp_rx_state {
	STP_FULL_SYNC = 0,
	STP_FULL_RESYNC1,
	STP_FULL_RESYNC2,
	STP_FULL_RESYNC3,
	STP_FULL_RESYNC4,
	STP_FULL_HDR1,
	STP_FULL_HDR2,
	STP_FULL_CS,
	STP_FULL_DATA,
	STP_FULL_CRC1,
	STP_FULL_CRC2,
};

struct btmtkuart_dev {
	struct hci_dev *hdev;
	struct serdev_device *serdev;

	struct clk *clk;
	struct clk *osc;
	struct regulator *vcc;
	struct gpio_desc *reset;
	struct gpio_desc *boot;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_runtime;
	struct pinctrl_state *pins_boot;
	speed_t	desired_speed;
	speed_t	curr_speed;

	struct work_struct tx_work;
	unsigned long tx_state;
	struct sk_buff_head txq;

	struct sk_buff *rx_skb;
	struct sk_buff *evt_skb;

	u8	stp_pad[6];
	u8	stp_cursor;
	u16	stp_dlen;
	u8	stp_type;
	u8	stp_txseq;
	u8	stp_txack;
	u8	stp_rxseq;
	bool	stp_full_set;
	bool	bootstrapped;

	/* Full-set STP RX state machine (BTIF/UART full mode). */
	enum mtk_stp_rx_state stp_full_state;
	bool	stp_prev_resync4;
	u8	stp_hdr[3];
	u8	stp_rx_buf[2048];
	u16	stp_rx_len;
	u16	stp_rx_crc;
	u8	stp_expect_rxseq;
	bool	stp_rxseq_valid;

	/* STP task 5 carries the MCU debug/exception text stream. */
	u8	dbg_buf[512];
	unsigned int dbg_len;

	/* Raw RX tracing, enabled only around the RF calibration command. */
	bool	rx_trace;

	/*
	 * Shared built-in SoC CONNSYS BTIF/STP state.
	 * Lock order: transport_lock -> wmt_lock -> tx_mutex -> tx_wire_lock.
	 * gps_rx_lock is a leaf spinlock.
	 */
	struct mutex transport_lock;
	struct mutex wmt_lock;
	struct mutex tx_mutex;
	spinlock_t tx_wire_lock;
	bool	frame_in_progress;
	bool	pending_ack;
	u8	pending_ack_seq;
	unsigned int btif_users;
	bool	bt_active;
	bool	gps_active;
	u32	ic_hw_ver;
	u32	ic_fw_ver;

	spinlock_t gps_rx_lock;
	mtk_stp_rx_cb_t gps_rx_cb;
	void	*gps_rx_priv;

	const struct btmtkuart_data *data;
	struct hci_uart hu;
};

static DEFINE_MUTEX(mtk_stp_dev_lock);
static struct btmtkuart_dev *g_soc_bdev;

#define btmtkuart_is_standalone(bdev)	\
	((bdev)->data->flags & BTMTKUART_FLAG_STANDALONE_HW)
#define btmtkuart_is_builtin_soc(bdev)	\
	!((bdev)->data->flags & BTMTKUART_FLAG_STANDALONE_HW)

static void btmtkuart_stp_wrap(struct btmtkuart_dev *bdev,
			     struct sk_buff *skb, u8 type)
{
	struct mtk_stp_hdr *shdr;
	u16 dlen = (skb->len & 0x0fff) | (type << 12);
	u16 crc = 0;

	if (bdev->stp_full_set)
		crc = btmtkuart_stp_crc(skb->data, skb->len);

	shdr = skb_push(skb, sizeof(*shdr));
	shdr->prefix = 0x80;
	shdr->dlen = cpu_to_be16(dlen);
	shdr->cs = 0;
	if (bdev->stp_full_set) {
		shdr->prefix |= ((bdev->stp_txseq & 0x7) << 3) |
				(bdev->stp_txack & 0x7);
		shdr->cs = shdr->prefix + (dlen >> 8) + (dlen & 0xff);
		bdev->stp_txseq = (bdev->stp_txseq + 1) & 0x7;
	}

	skb_put_u8(skb, crc & 0xff);
	skb_put_u8(skb, crc >> 8);
}

static int btmtkuart_calibration_result(const struct btmtk_wmt_hdr *hdr,
				       const u8 *data, size_t len)
{
	if (hdr->flag)
		return -EIO;
	if (!len || le16_to_cpu(hdr->dlen) != len + 1)
		return -EPROTO;

	return data[0];
}

static int btmtkuart_recv_wmt(struct btmtkuart_dev *bdev,
			     const u8 *data, size_t len)
{
	if (!bdev->evt_skb) {
		bdev->evt_skb = bt_skb_alloc(bdev->stp_dlen + len, GFP_ATOMIC);
		if (!bdev->evt_skb)
			return -ENOMEM;
	}

	if (len > skb_tailroom(bdev->evt_skb))
		return -EMSGSIZE;

	skb_put_data(bdev->evt_skb, data, len);
	return 0;
}

static void btmtkuart_tx_wakeup(struct btmtkuart_dev *bdev);

static void btmtkuart_flush_pending_ack_locked(struct btmtkuart_dev *bdev)
{
	u8 ack[4];

	if (!bdev->pending_ack)
		return;

	bdev->pending_ack = false;
	ack[0] = 0x80 | (bdev->pending_ack_seq & 0x7);
	ack[1] = 0x00;
	ack[2] = 0x00;
	ack[3] = (ack[0] + ack[1] + ack[2]) & 0xff;

	serdev_device_write_buf(bdev->serdev, ack, sizeof(ack));
}

static int btmtkuart_stp_tx_frame(struct btmtkuart_dev *bdev, u8 stp_type,
				  const u8 *payload, size_t len)
{
	struct sk_buff *skb;
	size_t total_len = sizeof(struct mtk_stp_hdr) + len + MTK_STP_TLR_SIZE;
	size_t written_total = 0;
	unsigned long flags;
	int retry = 200;
	int ret = 0;

	skb = alloc_skb(total_len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	skb_reserve(skb, sizeof(struct mtk_stp_hdr));
	skb_put_data(skb, payload, len);

	mutex_lock(&bdev->tx_mutex);

	spin_lock_irqsave(&bdev->tx_wire_lock, flags);
	btmtkuart_stp_wrap(bdev, skb, stp_type);
	bdev->frame_in_progress = true;
	spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);

	mtk_consys_btif_wakeup();

	while (written_total < skb->len && retry-- > 0) {
		int written;

		spin_lock_irqsave(&bdev->tx_wire_lock, flags);
		written = serdev_device_write_buf(bdev->serdev,
						  skb->data + written_total,
						  skb->len - written_total);
		spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);

		if (written > 0) {
			written_total += written;
			retry = 200;
		} else {
			usleep_range(500, 1000);
		}
	}

	spin_lock_irqsave(&bdev->tx_wire_lock, flags);
	bdev->frame_in_progress = false;
	btmtkuart_flush_pending_ack_locked(bdev);
	spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);

	if (written_total < skb->len)
		ret = -ETIMEDOUT;
	else
		serdev_device_wait_until_sent(bdev->serdev, msecs_to_jiffies(100));

	mutex_unlock(&bdev->tx_mutex);

	if (stp_type == 4)
		bt_dev_dbg(bdev->hdev, "Builtin WMT sync: wrote %zu of %u bytes",
			   written_total, skb->len);

	kfree_skb(skb);
	return ret;
}

static int mtk_hci_wmt_sync(struct hci_dev *hdev,
			    struct btmtk_hci_wmt_params *wmt_params)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	const __be16 *func_status;
	u32 hlen, status = BTMTK_WMT_INVALID;
	struct btmtk_wmt_hdr *wmt_evt;
	struct btmtk_hci_wmt_cmd *wc;
	struct btmtk_wmt_hdr *hdr;
	int err;

	/* Send the WMT command and wait until the WMT event returns */
	hlen = sizeof(*hdr) + wmt_params->dlen;
	if (hlen > 255)
		return -EINVAL;

	wc = kzalloc(hlen, GFP_KERNEL);
	if (!wc)
		return -ENOMEM;

	hdr = &wc->hdr;
	hdr->dir = 1;
	hdr->op = wmt_params->op;
	hdr->dlen = cpu_to_le16(wmt_params->dlen + 1);
	hdr->flag = wmt_params->flag;
	if (wmt_params->dlen && wmt_params->data)
		memcpy(wc->data, wmt_params->data, wmt_params->dlen);

	mutex_lock(&bdev->wmt_lock);

	mtk_consys_btif_wakeup();

	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;

	set_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);

	if (btmtkuart_is_builtin_soc(bdev)) {
		bt_dev_info(hdev, "Builtin WMT sync: op=0x%02x flag=0x%02x dlen=%d (hlen=%d)",
			    wmt_params->op, wmt_params->flag, wmt_params->dlen, hlen);

		err = btmtkuart_stp_tx_frame(bdev, 4, (const u8 *)wc, hlen);
		if (err < 0) {
			clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);
			goto err_free_wc;
		}
	} else {
		err = __hci_cmd_send(hdev, 0xfc6f, hlen, wc);
		if (err < 0) {
			clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);
			goto err_free_wc;
		}
	}

	/* The vendor specific WMT commands are all answered by a vendor
	 * specific event and will not have the Command Status or Command
	 * Complete as with usual HCI command flow control.
	 *
	 * After sending the command, wait for BTMTKUART_TX_WAIT_VND_EVT
	 * state to be cleared. The driver specific event receive routine
	 * will clear that state and with that indicate completion of the
	 * WMT command.
	 */
	/*
	 * RF calibration is by far the slowest WMT command (the vendor's
	 * stock log shows ~1.1 s, but a cold first run can take longer), so
	 * allow more than the generic HCI init timeout before declaring the
	 * MCU unresponsive.
	 */
	err = wait_on_bit_timeout(&bdev->tx_state, BTMTKUART_TX_WAIT_VND_EVT,
				  TASK_INTERRUPTIBLE,
				  wmt_params->op == 0x14 ? 30 * HZ : HCI_INIT_TIMEOUT);
	if (err == -EINTR) {
		bt_dev_err(hdev, "Execution of wmt command interrupted");
		clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);
		goto err_free_wc;
	}

	if (err) {
		bt_dev_err(hdev, "Execution of wmt command timed out");
		clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);
		err = -ETIMEDOUT;
		goto err_free_wc;
	}

	/* Parse and handle the return WMT event */
	wmt_evt = bdev->evt_skb ?
		skb_pull_data(bdev->evt_skb, sizeof(*wmt_evt)) : NULL;
	if (!wmt_evt) {
		bt_dev_err(hdev, "WMT event too short (%u bytes)",
			   bdev->evt_skb ? bdev->evt_skb->len : 0);
		err = -EINVAL;
		goto err_free_wc;
	}

	bt_dev_info(hdev, "WMT evt: dir=%d op=0x%02x dlen=%d flag=0x%02x",
		    wmt_evt->dir, wmt_evt->op,
		    le16_to_cpu(wmt_evt->dlen), wmt_evt->flag);

	if (wmt_evt->dir != 2 ||
	    le16_to_cpu(wmt_evt->dlen) != bdev->evt_skb->len + 1) {
		err = -EPROTO;
		goto err_free_wc;
	}

	if (wmt_evt->op != hdr->op) {
		bt_dev_err(hdev, "Wrong op received %d expected %d",
			   wmt_evt->op, hdr->op);
		err = -EIO;
		goto err_free_wc;
	}

	switch (wmt_evt->op) {
	case BTMTK_WMT_SEMAPHORE:
		if (wmt_evt->flag == 2)
			status = BTMTK_WMT_PATCH_UNDONE;
		else
			status = BTMTK_WMT_PATCH_DONE;
		break;
	case BTMTK_WMT_FUNC_CTRL:
		func_status = skb_pull_data(bdev->evt_skb, sizeof(*func_status));
		if (!func_status) {
			/* A plain enable/disable request is acked with just
			 * the WMT header and no trailing status word; the
			 * result is carried in the header's own flag byte.
			 */
			status = wmt_evt->flag ? BTMTK_WMT_ON_UNDONE :
						       BTMTK_WMT_ON_DONE;
			break;
		}

		if (get_unaligned_be16(func_status) == 0x404)
			status = BTMTK_WMT_ON_DONE;
		else if (get_unaligned_be16(func_status) == 0x420)
			status = BTMTK_WMT_ON_PROGRESS;
		else
			status = BTMTK_WMT_ON_UNDONE;
		break;
	case BTMTK_WMT_REGISTER:
		if (bdev->evt_skb->len >= 11) {
			status = get_unaligned_le32(bdev->evt_skb->data + 7);
			bt_dev_info(hdev, "WMT REGISTER: addr=0x%08x, val=0x%08x",
				    get_unaligned_le32(bdev->evt_skb->data + 3), status);
		} else {
			status = wmt_evt->flag;
			bt_dev_info(hdev, "WMT REGISTER: flag=%u (dlen=%u)",
				    status, le16_to_cpu(wmt_evt->dlen));
		}
		break;
	case BTMTK_WMT_PATCH_DWNLD:
	case BTMTK_WMT_RST:
	case BTMTK_WMT_TEST:
	case BTMTK_WMT_HIF:
		status = wmt_evt->flag;
		break;
	case 0x14:	/* RF calibration */
		err = btmtkuart_calibration_result(wmt_evt,
						  bdev->evt_skb->data,
						  bdev->evt_skb->len);
		if (err < 0)
			goto err_free_wc;
		status = err;
		err = 0;
		break;
	}

	if (wmt_params->status)
		*wmt_params->status = status;

err_free_wc:
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;
	mutex_unlock(&bdev->wmt_lock);
	kfree(wc);

	return err;
}

static int btmtkuart_recv_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	struct hci_event_hdr *hdr = (void *)skb->data;
	u8 event = hdr->evt;
	int err;

	/* When someone waits for the WMT event, the skb is being cloned
	 * and being processed the events from there then.
	 */
	if (event == HCI_EV_WMT &&
	    test_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state)) {
		bdev->evt_skb = skb_clone(skb, GFP_KERNEL);
		if (!bdev->evt_skb) {
			err = -ENOMEM;
			goto err_out;
		}
		skb_pull(bdev->evt_skb, sizeof(*hdr));
	}

	err = hci_recv_frame(hdev, skb);
	if (err < 0)
		goto err_free_skb;

	if (event == HCI_EV_WMT) {
		if (test_and_clear_bit(BTMTKUART_TX_WAIT_VND_EVT,
				       &bdev->tx_state)) {
			/* Barrier to sync with other CPUs */
			smp_mb__after_atomic();
			wake_up_bit(&bdev->tx_state, BTMTKUART_TX_WAIT_VND_EVT);
		}
	}

	return 0;

err_free_skb:
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;

err_out:
	return err;
}

static const struct h4_recv_pkt mtk_recv_pkts[] = {
	{ H4_RECV_ACL,      .recv = hci_recv_frame },
	{ H4_RECV_SCO,      .recv = hci_recv_frame },
	{ H4_RECV_EVENT,    .recv = btmtkuart_recv_event },
};

static void btmtkuart_tx_work(struct work_struct *work)
{
	struct btmtkuart_dev *bdev = container_of(work, struct btmtkuart_dev,
						   tx_work);
	struct serdev_device *serdev = bdev->serdev;
	struct hci_dev *hdev = bdev->hdev;

	while (1) {
		clear_bit(BTMTKUART_TX_STATE_WAKEUP, &bdev->tx_state);

		while (1) {
			struct sk_buff *skb = skb_dequeue(&bdev->txq);
			unsigned long flags;
			int retry = 100;
			int len;

			if (!skb)
				break;

			mutex_lock(&bdev->tx_mutex);

			if (!skb->cb[0]) {
				spin_lock_irqsave(&bdev->tx_wire_lock, flags);
				btmtkuart_stp_wrap(bdev, skb, 0);
				skb->cb[0] = 1;
				bdev->frame_in_progress = true;
				spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);
			}

			mtk_consys_btif_wakeup();

			while (skb->len > 0 && retry-- > 0) {
				spin_lock_irqsave(&bdev->tx_wire_lock, flags);
				len = serdev_device_write_buf(serdev, skb->data,
							      skb->len);
				spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);

				if (len > 0) {
					bt_dev_dbg(hdev, "btmtkuart_tx_work: wrote %d of %d bytes",
						   len, skb->len);
					hdev->stat.byte_tx += len;
					skb_pull(skb, len);
					retry = 100;
				} else {
					usleep_range(500, 1000);
				}
			}

			spin_lock_irqsave(&bdev->tx_wire_lock, flags);
			bdev->frame_in_progress = false;
			btmtkuart_flush_pending_ack_locked(bdev);
			spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);

			mutex_unlock(&bdev->tx_mutex);

			if (skb->len == 0) {
				switch (hci_skb_pkt_type(skb)) {
				case HCI_COMMAND_PKT:
					hdev->stat.cmd_tx++;
					break;
				case HCI_ACLDATA_PKT:
					hdev->stat.acl_tx++;
					break;
				case HCI_SCODATA_PKT:
					hdev->stat.sco_tx++;
					break;
				}
			} else {
				bt_dev_warn(hdev, "btmtkuart_tx_work: dropped %u unsent bytes",
					    skb->len);
			}

			kfree_skb(skb);
		}

		if (!test_bit(BTMTKUART_TX_STATE_WAKEUP, &bdev->tx_state))
			break;
	}

	clear_bit(BTMTKUART_TX_STATE_ACTIVE, &bdev->tx_state);
}

static void btmtkuart_tx_wakeup(struct btmtkuart_dev *bdev)
{
	if (test_and_set_bit(BTMTKUART_TX_STATE_ACTIVE, &bdev->tx_state))
		set_bit(BTMTKUART_TX_STATE_WAKEUP, &bdev->tx_state);

	schedule_work(&bdev->tx_work);
}

static const unsigned char *
mtk_stp_split(struct btmtkuart_dev *bdev, const unsigned char *data, int count,
	      int *sz_h4)
{
	struct mtk_stp_hdr *shdr;

	/*
	 * A full-set STP stream can contain bare ACK frames: a 4 byte header
	 * with dlen == 0 and no trailer. They carry no H:4 payload, so consume
	 * them here; otherwise the caller would spin on a zero length frame and
	 * the following header would inherit the missing trailer's padding.
	 */
	for (;;) {
		/* The cursor is reset when all the data of STP is consumed out */
		if (!bdev->stp_dlen && bdev->stp_cursor >= 6)
			bdev->stp_cursor = 0;

		/* Filling pad until all STP info is obtained */
		while (bdev->stp_cursor < 6 && count > 0) {
			bdev->stp_pad[bdev->stp_cursor] = *data;
			bdev->stp_cursor++;
			data++;
			count--;
		}

		/* Retrieve STP info and have a sanity check */
		while (!bdev->stp_dlen && bdev->stp_cursor >= 6) {
			u16 raw_dlen;

			shdr = (struct mtk_stp_hdr *)&bdev->stp_pad[2];
			raw_dlen = be16_to_cpu(shdr->dlen);

			/*
			 * In mandatory mode the prefix is exactly 0x80. Full-set
			 * mode encodes the TX sequence in bits 5:3 and the ACK in
			 * bits 2:0, so only bit 7 (start) and bit 6 (kind) may be
			 * tested here. Masking with 0xf8 wrongly rejects every
			 * frame whose sequence is non-zero.
			 */
			if ((shdr->prefix & 0xc0) == 0x80 &&
			    (raw_dlen & 0x0fff) <= 2048 &&
			    ((!bdev->stp_full_set && shdr->prefix == 0x80 &&
			      shdr->cs == 0) ||
			     shdr->cs == (u8)(shdr->prefix + (raw_dlen >> 8) +
					      (raw_dlen & 0xff)))) {
				bdev->stp_dlen = raw_dlen & 0x0fff;
				bdev->stp_type = (raw_dlen >> 12) & 0x0f;

				/*
				 * Full-set prefixes carry the peer's TX sequence
				 * and the ACK for our outstanding frame.
				 */
				if (bdev->stp_full_set || shdr->prefix != 0x80) {
					bdev->stp_full_set = true;
					bdev->stp_rxseq = (shdr->prefix >> 3) & 0x7;
				}
				break;
			}

			/* Shift pad left by 1 byte to search for 0x80 prefix */
			memmove(&bdev->stp_pad[0], &bdev->stp_pad[1], 5);
			bdev->stp_cursor = 5;

			while (bdev->stp_cursor < 6 && count > 0) {
				bdev->stp_pad[bdev->stp_cursor] = *data;
				bdev->stp_cursor++;
				data++;
				count--;
			}
		}

		/* Must have a header before anything can be classified. */
		if (bdev->stp_cursor < 6)
			return NULL;

		if (bdev->stp_dlen)
			break;

		/* Bare ACK: skip the 4 header bytes and look for the next one. */
		bdev->stp_cursor = 2;
		if (count <= 0)
			return NULL;
	}

	/* Translate to how much the size of data H4 can handle so far */
	*sz_h4 = min_t(int, count, bdev->stp_dlen);

	/* Update the remaining size of STP packet */
	bdev->stp_dlen -= *sz_h4;

	/* Data points to STP payload which can be handled by H4 */
	return data;
}

/*
 * Full-set STP is windowed: the peer only sends more frames once we acknowledge
 * the ones we consumed. The vendor stack calls stp_send_ack() for every packet
 * it processes, so the host has to do the same.
 */
static void btmtkuart_stp_send_ack(struct btmtkuart_dev *bdev)
{
	unsigned long flags;
	u8 ack[4];

	spin_lock_irqsave(&bdev->tx_wire_lock, flags);

	/*
	 * The vendor ACK carries the sequence number of the last frame received
	 * (stp_send_ack() uses parser.seq directly), not the next expected one.
	 */
	bdev->stp_txack = bdev->stp_rxseq & 0x7;

	if (bdev->frame_in_progress) {
		bdev->pending_ack = true;
		bdev->pending_ack_seq = bdev->stp_txack;
		spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);
		return;
	}

	ack[0] = 0x80 | bdev->stp_txack;
	ack[1] = 0x00;
	ack[2] = 0x00;
	ack[3] = (ack[0] + ack[1] + ack[2]) & 0xff;

	serdev_device_write_buf(bdev->serdev, ack, sizeof(ack));
	spin_unlock_irqrestore(&bdev->tx_wire_lock, flags);
}

static void btmtkuart_stp_reset_full_rx(struct btmtkuart_dev *bdev)
{
	bdev->stp_full_state = STP_FULL_SYNC;
	bdev->stp_prev_resync4 = false;
	bdev->stp_rx_len = 0;
	bdev->stp_dlen = 0;
	bdev->stp_rxseq_valid = false;
}

static void btmtkuart_dispatch_full_pkt(struct btmtkuart_dev *bdev)
{
	struct hci_dev *hdev = bdev->hdev;
	u8 seq = bdev->stp_rxseq & 0x7;

	if (!bdev->stp_rxseq_valid) {
		bdev->stp_expect_rxseq = (seq + 1) & 0x7;
		bdev->stp_rxseq_valid = true;
	} else if (seq == bdev->stp_expect_rxseq) {
		bdev->stp_expect_rxseq = (bdev->stp_expect_rxseq + 1) & 0x7;
	} else if (seq == ((bdev->stp_expect_rxseq - 1) & 0x7)) {
		/* Duplicate retransmission: ACK again and drop payload. */
		btmtkuart_stp_send_ack(bdev);
		return;
	} else {
		bt_dev_dbg(hdev, "STP RX seq jump: got=%u expect=%u",
			   seq, bdev->stp_expect_rxseq);
		bdev->stp_expect_rxseq = (seq + 1) & 0x7;
	}

	btmtkuart_stp_send_ack(bdev);

	switch (bdev->stp_type) {
	case 0: /* BT H:4 */
		bdev->rx_skb = h4_recv_buf(&bdev->hu, bdev->rx_skb,
					   bdev->stp_rx_buf, bdev->stp_dlen,
					   mtk_recv_pkts,
					   ARRAY_SIZE(mtk_recv_pkts));
		if (IS_ERR(bdev->rx_skb)) {
			int err = PTR_ERR(bdev->rx_skb);

			bt_dev_err(hdev,
				   "Frame reassembly failed (%d), STP task=0 seq=%u len=%u",
				   err, seq, bdev->stp_dlen);
			print_hex_dump(KERN_INFO, "[btmtk_bad_h4] ",
				       DUMP_PREFIX_OFFSET, 16, 1,
				       bdev->stp_rx_buf,
				       min_t(int, bdev->stp_dlen, 64), true);
			bdev->rx_skb = NULL;
		}
		break;
	case 2: { /* GPS */
		unsigned long flags;
		mtk_stp_rx_cb_t cb;
		void *priv;

		spin_lock_irqsave(&bdev->gps_rx_lock, flags);
		cb = bdev->gps_rx_cb;
		priv = bdev->gps_rx_priv;
		if (cb)
			cb(bdev->stp_rx_buf, bdev->stp_dlen, priv);
		spin_unlock_irqrestore(&bdev->gps_rx_lock, flags);
		break;
	}
	case 4: /* WMT */
		if (test_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state)) {
			int err = btmtkuart_recv_wmt(bdev, bdev->stp_rx_buf,
						     bdev->stp_dlen);
			if (err) {
				bt_dev_err(hdev,
					   "WMT frame reassembly failed (%d)",
					   err);
			} else if (test_and_clear_bit(BTMTKUART_TX_WAIT_VND_EVT,
						      &bdev->tx_state)) {
				smp_mb__after_atomic();
				wake_up_bit(&bdev->tx_state,
					    BTMTKUART_TX_WAIT_VND_EVT);
			}
		}
		break;
	case 5: /* MCU debug/exception text */
		bt_dev_err(hdev, "MCU: %.*s", bdev->stp_dlen, bdev->stp_rx_buf);
		break;
	case 6: /* INFO / FW runtime log */
		bt_dev_dbg(hdev, "STP INFO task len=%u", bdev->stp_dlen);
		break;
	default:
		bt_dev_dbg(hdev, "STP ignoring task=%u seq=%u len=%u",
			   bdev->stp_type, seq, bdev->stp_dlen);
		break;
	}
}

static void btmtkuart_recv_full_stp(struct btmtkuart_dev *bdev,
				    const u8 *data, size_t count)
{
	struct hci_dev *hdev = bdev->hdev;
	size_t pos = 0;

	while (pos < count) {
		u8 b = data[pos];

		switch (bdev->stp_full_state) {
		case STP_FULL_RESYNC1:
			bdev->stp_full_state = (b == 0x7f) ? STP_FULL_RESYNC2 :
							     STP_FULL_RESYNC1;
			break;
		case STP_FULL_RESYNC2:
			bdev->stp_full_state = (b == 0x7f) ? STP_FULL_RESYNC3 :
							     STP_FULL_RESYNC1;
			break;
		case STP_FULL_RESYNC3:
			bdev->stp_full_state = (b == 0x7f) ? STP_FULL_RESYNC4 :
							     STP_FULL_RESYNC1;
			break;
		case STP_FULL_RESYNC4:
			if (b == 0x7f) {
				bdev->stp_full_state = STP_FULL_SYNC;
				bdev->stp_prev_resync4 = true;
			} else {
				bdev->stp_full_state = STP_FULL_RESYNC1;
			}
			break;
		case STP_FULL_SYNC:
			if (b == 0x7f && bdev->stp_prev_resync4) {
				/* Skip extra trailing 0x7f sync bytes. */
			} else if (b == 0x7f) {
				bdev->stp_prev_resync4 = false;
				bdev->stp_full_state = STP_FULL_RESYNC2;
			} else if (b == 0x55) {
				bdev->stp_prev_resync4 = false;
			} else if ((b & 0xc0) == 0x80) {
				bdev->stp_prev_resync4 = false;
				bdev->stp_hdr[0] = b;
				bdev->stp_rxseq = (b >> 3) & 0x7;
				bdev->stp_full_state = STP_FULL_HDR1;
			} else {
				/* Stay in SYNC to skip mandatory trailer bytes. */
				bdev->stp_prev_resync4 = false;
			}
			break;
		case STP_FULL_HDR1:
			bdev->stp_hdr[1] = b;
			bdev->stp_type = (b & 0x70) >> 4;
			bdev->stp_dlen = (b & 0x0f) << 8;
			bdev->stp_full_state = STP_FULL_HDR2;
			break;
		case STP_FULL_HDR2:
			bdev->stp_hdr[2] = b;
			bdev->stp_dlen |= b;
			if (bdev->stp_dlen > sizeof(bdev->stp_rx_buf)) {
				bt_dev_warn_ratelimited(hdev,
							"STP bad len=%u task=%u, resyncing",
							bdev->stp_dlen,
							bdev->stp_type);
				bdev->stp_full_state = STP_FULL_RESYNC1;
			} else {
				bdev->stp_full_state = STP_FULL_CS;
			}
			break;
		case STP_FULL_CS:
			if ((u8)(bdev->stp_hdr[0] + bdev->stp_hdr[1] +
				 bdev->stp_hdr[2]) != b) {
				bt_dev_warn_ratelimited(hdev,
							"STP header cs error (%02x %02x %02x %02x), resyncing",
							bdev->stp_hdr[0],
							bdev->stp_hdr[1],
							bdev->stp_hdr[2], b);
				bdev->stp_full_state = STP_FULL_RESYNC1;
			} else if (bdev->stp_dlen == 0) {
				/* Bare ACK frame */
				bdev->stp_full_state = STP_FULL_SYNC;
			} else {
				bdev->stp_rx_len = 0;
				bdev->stp_full_state = STP_FULL_DATA;
			}
			break;
		case STP_FULL_DATA: {
			size_t n = min_t(size_t, count - pos,
					 bdev->stp_dlen - bdev->stp_rx_len);

			memcpy(bdev->stp_rx_buf + bdev->stp_rx_len,
			       data + pos, n);
			pos += n;
			bdev->stp_rx_len += n;
			if (bdev->stp_rx_len == bdev->stp_dlen)
				bdev->stp_full_state = STP_FULL_CRC1;
			continue;
		}
		case STP_FULL_CRC1:
			bdev->stp_rx_crc = b;
			bdev->stp_full_state = STP_FULL_CRC2;
			break;
		case STP_FULL_CRC2: {
			u16 calc;

			bdev->stp_rx_crc |= ((u16)b) << 8;
			bdev->stp_full_state = STP_FULL_SYNC;

			calc = btmtkuart_stp_crc(bdev->stp_rx_buf,
						 bdev->stp_dlen);
			if (calc != bdev->stp_rx_crc && bdev->stp_type != 5) {
				bt_dev_warn_ratelimited(hdev,
							"STP CRC error (task=%u seq=%u len=%u got=0x%04x calc=0x%04x)",
							bdev->stp_type,
							bdev->stp_rxseq,
							bdev->stp_dlen,
							bdev->stp_rx_crc, calc);
			} else {
				btmtkuart_dispatch_full_pkt(bdev);
			}
			break;
		}
		}

		pos++;
	}
}

static void btmtkuart_recv(struct hci_dev *hdev, const u8 *data, size_t count)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	const unsigned char *p_left = data, *p_h4;
	int sz_left = count, sz_h4, adv;
	int err;

	if (bdev->rx_trace) {
		ktime_t now = ktime_get();

		bt_dev_info(hdev, "RX at %lld us, count=%zu", ktime_to_us(now),
			    count);
		print_hex_dump(KERN_INFO, "[btmtk_rx] ", DUMP_PREFIX_OFFSET, 16,
			       1, data, min_t(size_t, count, 512), true);
	} else {
		bt_dev_dbg(hdev, "btmtkuart_recv: count=%zu", count);
	}

	if (bdev->stp_full_set) {
		btmtkuart_recv_full_stp(bdev, data, count);
		return;
	}

	while (sz_left > 0) {
		/*  The serial data received from MT7622 BT controller is
		 *  at all time padded around with the STP header and tailer.
		 *
		 *  A full STP packet is looking like
		 *   -----------------------------------
		 *  | STP header  |  H:4   | STP tailer |
		 *   -----------------------------------
		 *  but it doesn't guarantee to contain a full H:4 packet which
		 *  means that it's possible for multiple STP packets forms a
		 *  full H:4 packet that means extra STP header + length doesn't
		 *  indicate a full H:4 frame, things can fragment. Whose length
		 *  recorded in STP header just shows up the most length the
		 *  H:4 engine can handle currently.
		 */

		p_h4 = mtk_stp_split(bdev, p_left, sz_left, &sz_h4);
		if (!p_h4)
			break;

		adv = p_h4 - p_left;
		sz_left -= adv;
		p_left += adv;

		if (bdev->stp_type == 4) {
			/* WMT event on STP type 4 (CONNSYS builtin SoC) */
			if (test_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state)) {
				err = btmtkuart_recv_wmt(bdev, p_h4, sz_h4);
				if (err) {
					bt_dev_err(hdev, "WMT frame reassembly failed (%d)", err);
				} else if (bdev->stp_dlen == 0) {
					if (test_and_clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state)) {
						smp_mb__after_atomic();
						wake_up_bit(&bdev->tx_state, BTMTKUART_TX_WAIT_VND_EVT);
					}
				}
			}
		} else if (bdev->stp_type == 5) {
			/*
			 * Firmware debug/exception text. Frame it here so the
			 * actual assertion message reaches the kernel log
			 * instead of being dropped by the H:4 reassembler.
			 */
			unsigned int n = min_t(unsigned int, sz_h4,
					       sizeof(bdev->dbg_buf) - 1 -
					       bdev->dbg_len);

			memcpy(bdev->dbg_buf + bdev->dbg_len, p_h4, n);
			bdev->dbg_len += n;

			if (bdev->stp_dlen == 0) {
				bdev->dbg_buf[bdev->dbg_len] = '\0';
				bt_dev_err(hdev, "MCU: %s", bdev->dbg_buf);
				bdev->dbg_len = 0;
			}
		} else if (bdev->stp_type == 2) {
			/* GPS task (STP task 2) payload stream. */
			unsigned long flags;
			mtk_stp_rx_cb_t cb;
			void *priv;

			spin_lock_irqsave(&bdev->gps_rx_lock, flags);
			cb = bdev->gps_rx_cb;
			priv = bdev->gps_rx_priv;
			if (cb)
				cb(p_h4, sz_h4, priv);
			spin_unlock_irqrestore(&bdev->gps_rx_lock, flags);
		} else if (bdev->stp_type == 0) {
			/* Standard Bluetooth H4 frame */
			bdev->rx_skb = h4_recv_buf(&bdev->hu, bdev->rx_skb, p_h4,
						   sz_h4, mtk_recv_pkts,
						   ARRAY_SIZE(mtk_recv_pkts));
			if (IS_ERR(bdev->rx_skb)) {
				err = PTR_ERR(bdev->rx_skb);
				bt_dev_err(bdev->hdev,
					   "Frame reassembly failed (%d), STP task=%u seq=%u len=%d remaining=%u",
					   err, bdev->stp_type, bdev->stp_rxseq,
					   sz_h4, bdev->stp_dlen);
				print_hex_dump(KERN_INFO, "[btmtk_bad_h4] ",
					       DUMP_PREFIX_OFFSET, 16, 1, p_h4,
					       min_t(int, sz_h4, 64), true);
				bdev->rx_skb = NULL;
			}
		}

		/*
		 * Acknowledge every completely received full-set frame, not just
		 * the ones carrying a WMT event we happen to be waiting for.
		 * The MCU retransmits an unacknowledged frame forever, which
		 * stalls the whole STP window.
		 */
		if (bdev->stp_dlen == 0 && bdev->stp_full_set)
			btmtkuart_stp_send_ack(bdev);

		sz_left -= sz_h4;
		p_left += sz_h4;
	}
}

static size_t btmtkuart_receive_buf(struct serdev_device *serdev,
				    const u8 *data, size_t count)
{
	struct btmtkuart_dev *bdev = serdev_device_get_drvdata(serdev);

	btmtkuart_recv(bdev->hdev, data, count);

	bdev->hdev->stat.byte_rx += count;

	return count;
}

static void btmtkuart_write_wakeup(struct serdev_device *serdev)
{
	struct btmtkuart_dev *bdev = serdev_device_get_drvdata(serdev);

	btmtkuart_tx_wakeup(bdev);
}

static const struct serdev_device_ops btmtkuart_client_ops = {
	.receive_buf = btmtkuart_receive_buf,
	.write_wakeup = btmtkuart_write_wakeup,
};

static int btmtkuart_transport_get(struct btmtkuart_dev *bdev)
{
	struct hci_dev *hdev = bdev->hdev;
	struct device *dev = &bdev->serdev->dev;
	int err;

	if (bdev->btif_users > 0) {
		bdev->btif_users++;
		return 0;
	}

	err = serdev_device_open(bdev->serdev);
	if (err) {
		bt_dev_err(hdev, "Unable to open UART device %s",
			   dev_name(dev));
		return err;
	}

	/* BTIF is an internal bus interface with fixed baud / bus timing */
	serdev_device_set_flow_control(bdev->serdev, false);

	mtk_consys_btif_hw_init();

	bdev->stp_cursor = 2;
	bdev->stp_dlen = 0;
	bdev->stp_type = 0;
	btmtkuart_stp_reset_full_rx(bdev);
	bdev->frame_in_progress = false;
	bdev->pending_ack = false;
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;

	bt_dev_info(hdev, "btmtkuart_open: BTIF initialized, stp_cursor=2");

	/* Enable the power domain and clock the device requires */
	pm_runtime_enable(dev);
	err = pm_runtime_resume_and_get(dev);
	if (err < 0)
		goto err_disable_rpm;

	err = clk_prepare_enable(bdev->clk);
	if (err < 0)
		goto err_put_rpm;

	bdev->btif_users = 1;
	return 0;

err_put_rpm:
	pm_runtime_put_sync(dev);
err_disable_rpm:
	pm_runtime_disable(dev);
	serdev_device_close(bdev->serdev);
	return err;
}

static void btmtkuart_transport_put(struct btmtkuart_dev *bdev)
{
	struct device *dev = &bdev->serdev->dev;

	if (bdev->btif_users == 0)
		return;

	bdev->btif_users--;
	if (bdev->btif_users > 0)
		return;

	clk_disable_unprepare(bdev->clk);
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);

	serdev_device_close(bdev->serdev);
}

static int btmtkuart_open(struct hci_dev *hdev)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	struct device *dev;
	int err;

	if (btmtkuart_is_builtin_soc(bdev)) {
		mutex_lock(&bdev->transport_lock);
		err = btmtkuart_transport_get(bdev);
		if (!err)
			bdev->bt_active = true;
		mutex_unlock(&bdev->transport_lock);
		return err;
	}

	err = serdev_device_open(bdev->serdev);
	if (err) {
		bt_dev_err(hdev, "Unable to open UART device %s",
			   dev_name(&bdev->serdev->dev));
		goto err_open;
	}

	if (bdev->curr_speed != bdev->desired_speed)
		err = serdev_device_set_baudrate(bdev->serdev, 115200);
	else
		err = serdev_device_set_baudrate(bdev->serdev,
						 bdev->desired_speed);

	if (err < 0) {
		bt_dev_err(hdev, "Unable to set baudrate UART device %s",
			   dev_name(&bdev->serdev->dev));
		goto err_serdev_close;
	}

	serdev_device_set_flow_control(bdev->serdev, false);

	mtk_consys_btif_hw_init();

	bdev->stp_cursor = 2;
	bdev->stp_dlen = 0;
	bdev->stp_type = 0;
	bdev->evt_skb = NULL;

	bt_dev_info(hdev, "btmtkuart_open: BTIF initialized, stp_cursor=2");

	dev = &bdev->serdev->dev;

	/* Enable the power domain and clock the device requires */
	pm_runtime_enable(dev);
	err = pm_runtime_resume_and_get(dev);
	if (err < 0)
		goto err_disable_rpm;

	err = clk_prepare_enable(bdev->clk);
	if (err < 0)
		goto err_put_rpm;

	return 0;

err_put_rpm:
	pm_runtime_put_sync(dev);
err_disable_rpm:
	pm_runtime_disable(dev);
err_serdev_close:
	serdev_device_close(bdev->serdev);
err_open:
	return err;
}

static int btmtkuart_close(struct hci_dev *hdev)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	struct device *dev = &bdev->serdev->dev;

	if (btmtkuart_is_builtin_soc(bdev)) {
		mutex_lock(&bdev->transport_lock);
		bdev->bt_active = false;
		btmtkuart_transport_put(bdev);
		mutex_unlock(&bdev->transport_lock);
		return 0;
	}

	/* Shutdown the clock and power domain the device requires */
	clk_disable_unprepare(bdev->clk);
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);

	serdev_device_close(bdev->serdev);

	return 0;
}

static int btmtkuart_flush(struct hci_dev *hdev)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);

	if (btmtkuart_is_builtin_soc(bdev)) {
		mutex_lock(&bdev->transport_lock);
		skb_queue_purge(&bdev->txq);
		cancel_work_sync(&bdev->tx_work);

		kfree_skb(bdev->rx_skb);
		bdev->rx_skb = NULL;

		if (!bdev->gps_active) {
			serdev_device_write_flush(bdev->serdev);
			kfree_skb(bdev->evt_skb);
			bdev->evt_skb = NULL;
			bdev->stp_cursor = 2;
			bdev->stp_dlen = 0;
			bdev->stp_type = 0;
			btmtkuart_stp_reset_full_rx(bdev);
			bdev->frame_in_progress = false;
			bdev->pending_ack = false;
			bt_dev_info(hdev, "btmtkuart_flush: stp reset");
		} else {
			bt_dev_info(hdev, "btmtkuart_flush: GPS active, keeping STP state");
		}
		mutex_unlock(&bdev->transport_lock);
		return 0;
	}

	/* Flush any pending characters */
	serdev_device_write_flush(bdev->serdev);
	skb_queue_purge(&bdev->txq);

	cancel_work_sync(&bdev->tx_work);

	kfree_skb(bdev->rx_skb);
	bdev->rx_skb = NULL;
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;

	bdev->stp_cursor = 2;
	bdev->stp_dlen = 0;
	bdev->stp_type = 0;
	bdev->evt_skb = NULL;

	bt_dev_info(hdev, "btmtkuart_flush: stp reset");

	return 0;
}

static int btmtkuart_func_query(struct hci_dev *hdev)
{
	struct btmtk_hci_wmt_params wmt_params;
	int status, err;
	u8 param = 0;

	/* Query whether the function is enabled */
	wmt_params.op = BTMTK_WMT_FUNC_CTRL;
	wmt_params.flag = 4;
	wmt_params.dlen = sizeof(param);
	wmt_params.data = &param;
	wmt_params.status = &status;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to query function status (%d)", err);
		return err;
	}

	return status;
}

static int btmtkuart_change_baudrate(struct hci_dev *hdev)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	struct btmtk_hci_wmt_params wmt_params;
	__le32 baudrate;
	u8 param;
	int err;

	/* Indicate the device to enter the probe state the host is
	 * ready to change a new baudrate.
	 */
	baudrate = cpu_to_le32(bdev->desired_speed);
	wmt_params.op = BTMTK_WMT_HIF;
	wmt_params.flag = 1;
	wmt_params.dlen = 4;
	wmt_params.data = &baudrate;
	wmt_params.status = NULL;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to device baudrate (%d)", err);
		return err;
	}

	err = serdev_device_set_baudrate(bdev->serdev,
					 bdev->desired_speed);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to set up host baudrate (%d)",
			   err);
		return err;
	}

	serdev_device_set_flow_control(bdev->serdev, false);

	/* Send a dummy byte 0xff to activate the new baudrate */
	param = 0xff;
	err = serdev_device_write_buf(bdev->serdev, &param, sizeof(param));
	if (err < 0 || err < sizeof(param))
		return err;

	serdev_device_wait_until_sent(bdev->serdev, 0);

	/* Wait some time for the device changing baudrate done */
	usleep_range(20000, 22000);

	/* Test the new baudrate */
	wmt_params.op = BTMTK_WMT_TEST;
	wmt_params.flag = 7;
	wmt_params.dlen = 0;
	wmt_params.data = NULL;
	wmt_params.status = NULL;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to test new baudrate (%d)",
			   err);
		return err;
	}

	bdev->curr_speed = bdev->desired_speed;

	return 0;
}

static int btmtkuart_serdev_write_raw(struct btmtkuart_dev *bdev,
				      const u8 *data, size_t len)
{
	size_t written_total = 0;
	int retry = 200;

	/*
	 * The caller raises the BTIF wake line once per bulk transfer; pulsing it
	 * between fragments would reset the MCU side of the download.
	 */
	while (written_total < len && retry-- > 0) {
		int written = serdev_device_write_buf(bdev->serdev,
						      data + written_total,
						      len - written_total);
		if (written > 0) {
			written_total += written;
			retry = 200;
		} else {
			usleep_range(500, 1000);
		}
	}

	if (written_total < len)
		return -ETIMEDOUT;

	return 0;
}

#define MTK_PATCH_HDR_LEN	28
#define MTK_PATCH_CRC_LEN	2
#define MTK_PATCH_INFO_OFF	24
#define MTK_PATCH_ADDR_MASK	0xffffff00

struct btmtk_wmt_reg_data {
	u8 count;
	u8 flag_lo;
	u8 flag_hi;
	__le32 addr;
	__le32 val;
	__le32 mask;
} __packed;

static int btmtkuart_reg_read(struct hci_dev *hdev, u32 addr, u32 *val)
{
	struct btmtk_hci_wmt_params wmt_params;
	struct btmtk_wmt_reg_data reg_data = {
		.count = 0x01,
		.flag_lo = 0x00,
		.flag_hi = 0x01,
		.addr = cpu_to_le32(addr),
		.val = 0,
		.mask = cpu_to_le32(0xffffffff),
	};
	int err, status = 0;

	wmt_params.op = BTMTK_WMT_REGISTER;
	wmt_params.flag = 2; /* 2 = read */
	wmt_params.dlen = sizeof(reg_data);
	wmt_params.data = &reg_data;
	wmt_params.status = &status;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0) {
		bt_dev_err(hdev, "WMT reg read 0x%08x failed (%d)", addr, err);
		return err;
	}

	if (val)
		*val = status;

	return 0;
}

/*
 * Vendor STP PSM keeps the chip awake for the duration of a WMT operation:
 * wmt_lib_psm_disable() sends WMT_HOST_AWAKE_CMD before the command and
 * wmt_lib_psm_enable() releases it afterwards. Replaying the handshake before
 * every command is what the vendor stack does, and it is also what makes the
 * patch dispatch each WMT op instead of only acknowledging the STP frame.
 */
static int btmtkuart_wmt_host_awake(struct hci_dev *hdev)
{
	struct btmtk_hci_wmt_params p = {
		.op = BTMTK_WMT_WAKEUP,
		.flag = 0x02,
		.dlen = 0,
		.data = NULL,
		.status = NULL,
	};

	return mtk_hci_wmt_sync(hdev, &p);
}

static int btmtkuart_mt6853_bootstrap(struct hci_dev *hdev)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	struct btmtk_hci_wmt_params wmt_params;
	const struct firmware *fw;
	const u8 *payload_ptr;
	size_t payload_len, sent;
	u32 patch_info, patch_addr;
	u32 status = 0;
	int err;

	bt_dev_info(hdev, "Starting MT6853 CONNSYS bootstrap");

	bdev->stp_cursor = 2;
	bdev->stp_dlen = 0;
	bdev->stp_type = 0;

	/* Step 1: Request firmware patch */
	err = request_firmware(&fw, bdev->data->fwname, &bdev->serdev->dev);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to load firmware '%s' (%d)",
			   bdev->data->fwname, err);
		return err;
	}

	/*
	 * Patch file layout: 28 byte ALPS header, a 16-bit checksum, then the
	 * patch body. The vendor drops the checksum before the download
	 * (WMT_IC option OPT_PATCH_CHECKSUM), so the body starts at offset 30.
	 */
	if (fw->size <= MTK_PATCH_HDR_LEN + MTK_PATCH_CRC_LEN) {
		bt_dev_err(hdev, "Firmware too small (%zu bytes)", fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	payload_ptr = fw->data + MTK_PATCH_HDR_LEN + MTK_PATCH_CRC_LEN;
	payload_len = fw->size - MTK_PATCH_HDR_LEN - MTK_PATCH_CRC_LEN;

	/*
	 * The vendor wmt_launcher reads the 32-bit field at offset 24 and
	 * passes it to WMT_IOCTL_SET_PATCH_INFO with the low byte cleared.
	 * That low byte packs the download sequence/version; the remaining
	 * bytes are the PDA target address (0x0001c000 on this firmware).
	 * The MCU must be told the same address before the payload arrives.
	 */
	patch_info = get_unaligned_le32(fw->data + MTK_PATCH_INFO_OFF);
	patch_addr = patch_info & MTK_PATCH_ADDR_MASK;

	/*
	 * The ALPS header carries the build time, hardware version, software
	 * version and patch version. The vendor logs the same fields, and they
	 * are the only way to tell whether the shipped patch actually matches
	 * the ROM revision running on the chip.
	 */
	bt_dev_info(hdev,
		    "patch header: built=%.16s platform=%.4s hwver=0x%04x swver=0x%04x patchver=0x%04x",
		    fw->data,
		    fw->data + 16,
		    get_unaligned_be16(fw->data + 20),
		    get_unaligned_be16(fw->data + 22),
		    patch_info >> 16);
	bt_dev_info(hdev, "patch PDA target address 0x%08x (header 0x%08x)",
		    patch_addr, patch_info);
	bt_dev_info(hdev, "Downloading patch '%s': %zu bytes payload (fw total %zu)",
		    bdev->data->fwname, payload_len, fw->size);

	/* Step 1.4: HW Check (WMT Op 8 read of 0x80000008, vendor wmt_core_hw_check) */
	{
		u32 chipid = 0, hw_ver = 0, fw_ver = 0;

		err = btmtkuart_reg_read(hdev, 0x80000008, &chipid);
		if (err < 0) {
			bt_dev_err(hdev, "HW Check register read failed (%d)", err);
			release_firmware(fw);
			return err;
		}
		if (btmtkuart_reg_read(hdev, 0x80000000, &hw_ver) == 0)
			bdev->ic_hw_ver = hw_ver & 0xffff;
		else
			bt_dev_warn(hdev, "Failed to read GEN_HVR (0x80000000)");
		if (btmtkuart_reg_read(hdev, 0x80000004, &fw_ver) == 0)
			bdev->ic_fw_ver = fw_ver & 0xffff;
		else
			bt_dev_warn(hdev, "Failed to read GEN_FVR (0x80000004)");
		bt_dev_info(hdev, "HW Check: chipid=0x%04x (raw=0x%08x) hw_ver=0x%04x fw_ver=0x%04x",
			    chipid & 0xffff, chipid, bdev->ic_hw_ver, bdev->ic_fw_ver);
	}


	/*
	 * Step 2: Op 1 PDA configuration. Layout follows the vendor
	 * WMT_PATCH_PDA_CFG_CMD: target address, download size, scramble key,
	 * then the fixed 2f 02 02 00 configuration word.
	 */
	{
		u8 patch_addr_cmd[16] = {
			0x00, 0x00, 0x00, 0x00, /* PDA target address */
			0x00, 0x00, 0x00, 0x00, /* Payload size LE32 */
			0x00, 0x00, 0x00, 0x00, /* Scramble key = none */
			0x2f, 0x02, 0x02, 0x00,
		};
		put_unaligned_le32(patch_addr, &patch_addr_cmd[0]);
		put_unaligned_le32(payload_len, &patch_addr_cmd[4]);

		wmt_params.op = BTMTK_WMT_PATCH_DWNLD;
		wmt_params.flag = 0;
		wmt_params.dlen = sizeof(patch_addr_cmd);
		wmt_params.data = patch_addr_cmd;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0 || status != 0) {
			bt_dev_err(hdev, "Patch address announcement failed (err=%d, status=%u)",
				   err, status);
			release_firmware(fw);
			return err < 0 ? err : -EIO;
		}
	}

	bt_dev_info(hdev, "Patch address announced; streaming DMA payload...");

	/* Step 3: Stream Patch Payload RAW */
	{
		u8 dma_hdr[12] = { 0 };

		put_unaligned_le32(payload_len + 12, &dma_hdr[0]);

		/* One wake pulse for the whole PDA transfer */
		mtk_consys_btif_wakeup();

		err = btmtkuart_serdev_write_raw(bdev, dma_hdr, sizeof(dma_hdr));
		if (err < 0) {
			bt_dev_err(hdev, "Failed to send DMA header (%d)", err);
			release_firmware(fw);
			return err;
		}

		sent = 0;
		while (sent < payload_len) {
			size_t chunk_len = min_t(size_t, payload_len - sent, 1000);

			err = btmtkuart_serdev_write_raw(bdev, payload_ptr + sent, chunk_len);
			if (err < 0) {
				bt_dev_err(hdev, "Failed to stream chunk at %zu/%zu (%d)",
					   sent, payload_len, err);
				release_firmware(fw);
				return err;
			}
			sent += chunk_len;
		}

		serdev_device_wait_until_sent(bdev->serdev, msecs_to_jiffies(2000));

		/*
		 * serdev only guarantees the UART shift register is drained.
		 * Wait for the BTIF FIFO itself to report TEMT so the MCU has
		 * really consumed the last patch byte before the reset frame.
		 */
		if (mtk_consys_btif_wait_tx_empty(2000000))
			bt_dev_warn(hdev, "BTIF TX FIFO still busy after patch stream");

		/* Let the MCU finish writing the patch before it is reset. */
		msleep(100);
	}

	release_firmware(fw);
	bt_dev_info(hdev, "Patch payload streamed successfully (%zu bytes)", sent);

	bdev->stp_cursor = 2;
	bdev->stp_dlen = 0;
	bdev->stp_type = 0;

	/* Step 4: Op 7 Patch Reset / Activate */
	wmt_params.op = BTMTK_WMT_RST;
	wmt_params.flag = 0x04;
	wmt_params.dlen = 0;
	wmt_params.data = NULL;
	wmt_params.status = &status;

	for (int attempt = 0; attempt < 3; attempt++) {
		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err == 0 && status == 0)
			break;

		bt_dev_warn(hdev, "Patch reset attempt %d failed (err=%d, status=%u)",
			    attempt + 1, err, status);
		msleep(200);
	}

	if (err < 0 || status != 0) {
		bt_dev_err(hdev, "Patch reset failed (err=%d, status=%u)", err, status);
		return err < 0 ? err : -EIO;
	}

	/* Wait 20ms for MCU to boot from DLM patch */
	msleep(20);
	bt_dev_info(hdev, "Patch activated; MCU restarted from DLM");

	/*
	 * Step 7: negotiate STP options with the freshly restarted MCU. The
	 * vendor does this right after the patch reset in PDA mode
	 * (_wmt_soc_mode_ctrl -> init_table_1_2 / init_table_4 / init_table_5);
	 * without it the MCU does not answer functional control commands.
	 */
	/*
	 * The vendor's _wmt_soc_mode_ctrl() sequence is query, set, then query
	 * again to confirm the MCU accepted the new option word. Each command
	 * carries its opcode-specific parameter in the WMT header's flag byte,
	 * so the payload itself is empty for the queries.
	 */
	{
		wmt_params.op = BTMTK_WMT_HIF;
		wmt_params.flag = 0x04;
		wmt_params.dlen = 0;
		wmt_params.data = NULL;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0)
			bt_dev_warn(hdev, "STP option query failed (%d)", err);
		else
			bt_dev_info(hdev, "STP option query returned 0x%08x", status);
	}

	{
		/*
		 * Program the STP option word the vendor hardcodes in
		 * WMT_SET_STP_CMD (flags 0x01680edb, little endian on the wire).
		 */
		u8 set_stp[4] = { 0xdb, 0x0e, 0x68, 0x01 };

		wmt_params.op = BTMTK_WMT_HIF;
		wmt_params.flag = 0x03;
		wmt_params.dlen = sizeof(set_stp);
		wmt_params.data = set_stp;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0 || status != 0) {
			bt_dev_err(hdev, "STP option set failed (err=%d, status=%u)",
				   err, status);
			return err < 0 ? err : -EIO;
		}

		/*
		 * From this point on the MCU speaks the full-set framing, so the
		 * host side has to as well: seq/ack in the prefix, header
		 * checksum in cs and a CRC-16 trailer.
		 */
		bdev->stp_full_set = true;
		btmtkuart_stp_reset_full_rx(bdev);
		bdev->stp_txseq = 0;
		bdev->stp_txack = 7;

		bt_dev_info(hdev, "STP option word programmed; switched to full-set framing");
	}

	msleep(10);

	{
		/* Confirm the MCU now advertises the programmed options. */
		wmt_params.op = BTMTK_WMT_HIF;
		wmt_params.flag = 0x04;
		wmt_params.dlen = 0;
		wmt_params.data = NULL;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0)
			bt_dev_warn(hdev, "STP option re-query failed (%d)", err);
		else
			bt_dev_info(hdev, "STP option re-query returned 0x%08x", status);
	}

	{
		__le32 chipid = cpu_to_le32(0x00006853);

		wmt_params.op = BTMTK_WMT_TEST;
		wmt_params.flag = 0x11;
		wmt_params.dlen = sizeof(chipid);
		wmt_params.data = &chipid;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0 || status != 0) {
			bt_dev_err(hdev, "Set ChipID failed (err=%d, status=%u)",
				   err, status);
			return err < 0 ? err : -EIO;
		}
	}

	wmt_params.op = BTMTK_WMT_TEST;
	wmt_params.flag = 0x12;
	wmt_params.dlen = 0;
	wmt_params.data = NULL;
	wmt_params.status = &status;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0 || status != 0)
		bt_dev_warn(hdev, "A-die query returned status %u (err=%d); continuing",
			    status, err);

	/*
	 * Step 8: start RF calibration. The vendor's mtk_wcn_soc_sw_init()
	 * always runs wmt_stp_init_epa(), the BT/Wi-Fi TSSI configuration and
	 * finally WMT_CORE_START_RF_CALIBRATION_CMD (op 0x14, one byte 0x01)
	 * before it reports the subsystem ready. The BT function control
	 * handler in the patch waits for that calibration result: without it
	 * the MCU acknowledges the FUNC_CTRL frame but never emits the WMT
	 * status event.
	 */
	{
		/*
		 * Vendor order in mtk_wcn_soc_sw_init() before RF calibration:
		 * BT TSSI from Wi-Fi, then WMT_CORE_START_RF_CALIBRATION. The EPA
		 * step is conditional on coex_wmt_ant_mode_ex, which the device
		 * WMT_SOC.cfg leaves at 0, so the vendor skips it here. The TSSI
		 * payload is {from_wifi=3, target=0x0ec0} from WMT_SOC.cfg.
		 */
		u8 tssi[3] = { 0x03, 0xc0, 0x0e };

		/*
		 * Vendor consys_hw_vcn18_ctrl() programs the MT6359P RC-mode
		 * SRCLKEN votes before it enables the rails; without them the
		 * supplies drop when the MCU switches SRCLKEN during the
		 * calibration and the patch faults.
		 */
		err = mtk_consys_pmic_rc_setup();
		if (err < 0)
			bt_dev_warn(hdev, "PMIC RC-mode setup failed (%d)", err);

		/*
		 * XO_WCN is the MT6631 reference clock. Stock leaves it gated by
		 * the modem, which mainline never starts; enable it by hand or
		 * RF calibration runs without a clock.
		 */
		err = mtk_consys_xo_wcn_ctrl(true);
		if (err < 0)
			bt_dev_warn(hdev, "XO_WCN enable failed (%d)", err);

		/*
		 * Diagnostic probe: WMT_CORE_DUMP_LEVEL_04_CMD (op 0x0f) is a
		 * patch-only handler. If this answers while op 0x14 does not,
		 * the patch is running and only calibration is wedged; if it
		 * also stays silent, the WMT dispatch table itself is broken.
		 */
		{
			u8 dump_level[6] = { 0x04, 0x00, 0x00, 0x00, 0x00, 0x00 };

			btmtkuart_wmt_host_awake(hdev);

			wmt_params.op = 0x0f;
			wmt_params.flag = 0x04;
			wmt_params.dlen = sizeof(dump_level);
			wmt_params.data = dump_level;
			wmt_params.status = &status;

			err = mtk_hci_wmt_sync(hdev, &wmt_params);
			bt_dev_info(hdev, "probe op 0x0f: err=%d status=%u", err, status);
		}

		/* Vendor mtk_wcn_soc_calibration(): BT/Wi-Fi PALDO on first. */
		err = mtk_consys_bt_paldo_ctrl(true);
		if (err < 0)
			bt_dev_warn(hdev, "BT PALDO on failed (%d)", err);

		/*
		 * Vendor consys_hw_wifi_vcn33_ctrl() returns immediately for
		 * any A-die other than MT6635, so there is nothing to do for
		 * the MT6631 on this board. The VCN33_2 efuse rail is handled
		 * by the RC-mode votes above.
		 */

		/*
		 * The vendor STP PSM layer disables chip power save with
		 * WMT_HOST_AWAKE_CMD { 01 03 01 00 02 } before it runs any WMT
		 * operation during sw_init. Without that handshake the MCU only
		 * acknowledges the STP frame and never dispatches the WMT op.
		 */
		wmt_params.op = BTMTK_WMT_WAKEUP;
		wmt_params.flag = 0x02;
		wmt_params.dlen = 0;
		wmt_params.data = NULL;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		bt_dev_info(hdev, "bootstrap HOST_AWAKE: err=%d status=%u", err, status);

		{
			u8 lte_project = 0x01;

			wmt_params.op = 0x10;
			wmt_params.flag = 0x15;
			wmt_params.dlen = sizeof(lte_project);
			wmt_params.data = &lte_project;
			wmt_params.status = &status;
			err = mtk_hci_wmt_sync(hdev, &wmt_params);
			if (err < 0 || status)
				bt_dev_warn(hdev, "LTE project setup: err=%d status=%u",
					    err, status);
		}

		btmtkuart_wmt_host_awake(hdev);

		wmt_params.op = BTMTK_WMT_TEST;
		wmt_params.flag = 0x10;
		wmt_params.dlen = sizeof(tssi);
		wmt_params.data = tssi;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0)
			bt_dev_warn(hdev, "BT TSSI configuration failed (%d)", err);
		else
			bt_dev_info(hdev, "BT TSSI from WiFi: status=%u", status);
		/*
		 * WMT_CORE_START_RF_CALIBRATION_CMD is { 01 14 01 00 01 }:
		 * the start request lives in the WMT flag byte and there is no
		 * payload.
		 */
		btmtkuart_wmt_host_awake(hdev);

		wmt_params.op = 0x14;
		wmt_params.flag = 0x01;
		wmt_params.dlen = 0;
		wmt_params.data = NULL;
		wmt_params.status = &status;

		status = BTMTK_WMT_INVALID;
		bdev->rx_trace = true;
		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		bdev->rx_trace = false;

		if (err < 0 || status != 0x01) {
			u32 pc_log[42];
			int i, n;

			bt_dev_err(hdev, "RF calibration failed: err=%d result=%u",
				   err, status);
			n = mtk_consys_mcu_pc_log(pc_log, ARRAY_SIZE(pc_log));
			if (n > 0) {
				for (i = 0; i < n; i++)
					bt_dev_info(hdev, "MCU pc_log[%02d] = 0x%08x",
						    i, pc_log[i]);
			} else {
				bt_dev_warn(hdev, "MCU pc_log unavailable (%d)", n);
			}
			mtk_consys_bt_paldo_ctrl(false);
			return err < 0 ? err : -EIO;
		}
		bt_dev_info(hdev, "RF calibration completed");

		/* Vendor turns the BT PALDO back off after calibration, but
		 * keeps the CONNSYS clock buffer running while the chip stays
		 * powered (consys_clock_buffer_ctrl only closes on power-off). */
		mtk_consys_bt_paldo_ctrl(false);
	}

	bt_dev_info(hdev, "CONNSYS bootstrap completed");
	bdev->bootstrapped = true;
	return 0;
}

static int btmtkuart_setup(struct hci_dev *hdev)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	struct btmtk_hci_wmt_params wmt_params;
	ktime_t calltime, delta, rettime;
	struct btmtk_tci_sleep tci_sleep;
	unsigned long long duration;
	struct sk_buff *skb;
	int err, status;
	u8 param = 0x1;

	calltime = ktime_get();

	/* Wakeup MCUSYS is required for certain devices before we start to
	 * do any setups.
	 */
	if (test_bit(BTMTKUART_REQUIRED_WAKEUP, &bdev->tx_state)) {
		wmt_params.op = BTMTK_WMT_WAKEUP;
		wmt_params.flag = 3;
		wmt_params.dlen = 0;
		wmt_params.data = NULL;
		wmt_params.status = NULL;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0) {
			bt_dev_err(hdev, "Failed to wakeup the chip (%d)", err);
			return err;
		}

		clear_bit(BTMTKUART_REQUIRED_WAKEUP, &bdev->tx_state);
	}

	if (btmtkuart_is_standalone(bdev))
		btmtkuart_change_baudrate(hdev);

	if (btmtkuart_is_builtin_soc(bdev)) {
		u8 on_param = 1;

		mutex_lock(&bdev->transport_lock);
		if (!bdev->bootstrapped)
			err = btmtkuart_mt6853_bootstrap(hdev);
		else
			err = 0;
		mutex_unlock(&bdev->transport_lock);
		if (err < 0) {
			bt_dev_err(hdev, "MT6853 bootstrap failed (%d)", err);
			return err;
		}

		bt_dev_info(hdev, "Builtin CONNSYS: powering on Bluetooth function");

		/*
		 * Vendor: the STP PSM layer disables chip power save with
		 * WMT_HOST_AWAKE_CMD { 01 03 01 00 02 } before every WMT
		 * operation. The patch expects that handshake before it will
		 * run the BT function control handler.
		 */
		wmt_params.op = BTMTK_WMT_WAKEUP;
		wmt_params.flag = 0x02;
		wmt_params.dlen = 0;
		wmt_params.data = NULL;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0)
			bt_dev_warn(hdev, "HOST_AWAKE failed (%d)", err);

		/*
		 * Vendor wmt_func_bt_on() powers BT PALDO (VCN33_1_BT) before it
		 * issues the function control command. The patch's BT handler
		 * touches the PA path and takes the exception path when the
		 * supply is off.
		 */
		err = mtk_consys_bt_paldo_ctrl(true);
		if (err < 0)
			bt_dev_warn(hdev, "BT PALDO on failed (%d)", err);

		wmt_params.op = BTMTK_WMT_FUNC_CTRL;
		wmt_params.flag = 0; /* func_id: 0 = BT */
		wmt_params.dlen = sizeof(on_param);
		wmt_params.data = &on_param;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(hdev, &wmt_params);
		if (err < 0) {
			bt_dev_err(hdev, "Failed to power on Bluetooth func (%d)", err);
			bdev->bootstrapped = false;
			return err;
		}

		if (status != BTMTK_WMT_ON_DONE) {
			bt_dev_err(hdev, "Bluetooth func on returned non-zero status (%d)", status);
			bdev->bootstrapped = false;
			return -EIO;
		}

		bt_dev_info(hdev, "CONNSYS Bluetooth function enabled successfully!");
		goto ignore_func_on;
	}

	/* Query whether the firmware is already download */
	wmt_params.op = BTMTK_WMT_SEMAPHORE;
	wmt_params.flag = 1;
	wmt_params.dlen = 0;
	wmt_params.data = NULL;
	wmt_params.status = &status;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to query firmware status (%d)", err);
		return err;
	}

	if (status == BTMTK_WMT_PATCH_DONE) {
		bt_dev_info(hdev, "Firmware already downloaded");
		goto ignore_setup_fw;
	}

	/* Setup a firmware which the device definitely requires */
	err = btmtk_setup_firmware(hdev, bdev->data->fwname, mtk_hci_wmt_sync);
	if (err < 0)
		return err;

ignore_setup_fw:
	/* Query whether the device is already enabled */
	err = readx_poll_timeout(btmtkuart_func_query, hdev, status,
				 status < 0 || status != BTMTK_WMT_ON_PROGRESS,
				 2000, 5000000);
	/* -ETIMEDOUT happens */
	if (err < 0)
		return err;

	/* The other errors happen in btusb_mtk_func_query */
	if (status < 0)
		return status;

	if (status == BTMTK_WMT_ON_DONE) {
		bt_dev_info(hdev, "function already on");
		goto ignore_func_on;
	}

	/* Enable Bluetooth protocol */
	wmt_params.op = BTMTK_WMT_FUNC_CTRL;
	wmt_params.flag = 0;
	wmt_params.dlen = sizeof(param);
	wmt_params.data = &param;
	wmt_params.status = NULL;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to send wmt func ctrl (%d)", err);
		return err;
	}

ignore_func_on:
	if (btmtkuart_is_standalone(bdev)) {
		/* Apply the low power environment setup */
		tci_sleep.mode = 0x5;
		tci_sleep.duration = cpu_to_le16(0x640);
		tci_sleep.host_duration = cpu_to_le16(0x640);
		tci_sleep.host_wakeup_pin = 0;
		tci_sleep.time_compensation = 0;

		skb = __hci_cmd_sync(hdev, 0xfc7a, sizeof(tci_sleep), &tci_sleep,
				     HCI_INIT_TIMEOUT);
		if (IS_ERR(skb)) {
			err = PTR_ERR(skb);
			bt_dev_err(hdev, "Failed to apply low power setting (%d)", err);
			return err;
		}
		kfree_skb(skb);
	}

	if (btmtkuart_is_builtin_soc(bdev)) {
		const struct firmware *mac_fw;
		err = request_firmware_direct(&mac_fw, "mediatek/mt6853/BT_Addr", &bdev->serdev->dev);
		if (!err) {
			if (mac_fw->size >= 6) {
				bdaddr_t bdaddr;
				int i;
				/* proinfo stores big-endian: aa:bb:cc:dd:ee:ff */
				/* btmtk_set_bdaddr expects bdaddr_t where bdaddr.b is sent to 0xfc1a */
				for (i = 0; i < 6; i++)
					bdaddr.b[5 - i] = mac_fw->data[i];
				err = btmtk_set_bdaddr(hdev, &bdaddr);
				if (!err) {
					bacpy(&hdev->bdaddr, &bdaddr);
					bacpy(&hdev->setup_addr, &bdaddr);
					bt_dev_info(hdev, "Applied hardware BD_ADDR %pMR", &bdaddr);
				} else {
					bt_dev_warn(hdev, "Failed to set hardware BD_ADDR (%d)", err);
				}
			}
			release_firmware(mac_fw);
		}
	}

	rettime = ktime_get();
	delta = ktime_sub(rettime, calltime);
	duration = (unsigned long long)ktime_to_ns(delta) >> 10;

	bt_dev_info(hdev, "Device setup in %llu usecs", duration);

	return 0;
}

static int btmtkuart_shutdown(struct hci_dev *hdev)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	struct btmtk_hci_wmt_params wmt_params;
	u8 param = 0x0;
	int err;

	if (btmtkuart_is_builtin_soc(bdev))
		btmtkuart_wmt_host_awake(hdev);

	/* Disable the device */
	wmt_params.op = BTMTK_WMT_FUNC_CTRL;
	wmt_params.flag = 0;
	wmt_params.dlen = sizeof(param);
	wmt_params.data = &param;
	wmt_params.status = NULL;

	err = mtk_hci_wmt_sync(hdev, &wmt_params);
	if (err < 0) {
		bt_dev_err(hdev, "Failed to send wmt func ctrl (%d)", err);
		return err;
	}

	return 0;
}

static int btmtkuart_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtkuart_dev *bdev = hci_get_drvdata(hdev);
	int err;

	/* Prepend skb with frame type */
	memcpy(skb_push(skb, 1), &hci_skb_pkt_type(skb), 1);

	/* Make sure that there is enough rooms for STP header and trailer */
	if (unlikely(skb_headroom(skb) < sizeof(struct mtk_stp_hdr)) ||
	    (skb_tailroom(skb) < MTK_STP_TLR_SIZE)) {
		err = pskb_expand_head(skb, sizeof(struct mtk_stp_hdr), MTK_STP_TLR_SIZE,
				       GFP_ATOMIC);
		if (err < 0)
			return err;
	}

	/* Wrapped inside btmtkuart_tx_work() under tx_mutex + tx_wire_lock. */
	skb->cb[0] = 0;

	skb_queue_tail(&bdev->txq, skb);

	btmtkuart_tx_wakeup(bdev);
	return 0;
}

static int btmtkuart_parse_dt(struct serdev_device *serdev)
{
	struct btmtkuart_dev *bdev = serdev_device_get_drvdata(serdev);
	struct device_node *node = serdev->dev.of_node;
	u32 speed = 921600;
	int err;

	if (btmtkuart_is_standalone(bdev)) {
		of_property_read_u32(node, "current-speed", &speed);

		bdev->desired_speed = speed;

		bdev->vcc = devm_regulator_get(&serdev->dev, "vcc");
		if (IS_ERR(bdev->vcc)) {
			err = PTR_ERR(bdev->vcc);
			return err;
		}

		bdev->osc = devm_clk_get_optional(&serdev->dev, "osc");
		if (IS_ERR(bdev->osc)) {
			err = PTR_ERR(bdev->osc);
			return err;
		}

		bdev->boot = devm_gpiod_get_optional(&serdev->dev, "boot",
						     GPIOD_OUT_LOW);
		if (IS_ERR(bdev->boot)) {
			err = PTR_ERR(bdev->boot);
			return err;
		}

		bdev->pinctrl = devm_pinctrl_get(&serdev->dev);
		if (IS_ERR(bdev->pinctrl)) {
			err = PTR_ERR(bdev->pinctrl);
			return err;
		}

		bdev->pins_boot = pinctrl_lookup_state(bdev->pinctrl,
						       "default");
		if (IS_ERR(bdev->pins_boot) && !bdev->boot) {
			err = PTR_ERR(bdev->pins_boot);
			dev_err(&serdev->dev,
				"Should assign RXD to LOW at boot stage\n");
			return err;
		}

		bdev->pins_runtime = pinctrl_lookup_state(bdev->pinctrl,
							  "runtime");
		if (IS_ERR(bdev->pins_runtime)) {
			err = PTR_ERR(bdev->pins_runtime);
			return err;
		}

		bdev->reset = devm_gpiod_get_optional(&serdev->dev, "reset",
						      GPIOD_OUT_LOW);
		if (IS_ERR(bdev->reset)) {
			err = PTR_ERR(bdev->reset);
			return err;
		}
	} else if (btmtkuart_is_builtin_soc(bdev)) {
		bdev->clk = devm_clk_get(&serdev->dev, "ref");
		if (IS_ERR(bdev->clk))
			return PTR_ERR(bdev->clk);
	}

	return 0;
}

static int btmtkuart_probe(struct serdev_device *serdev)
{
	struct btmtkuart_dev *bdev;
	struct device_node *consys_np;
	struct hci_dev *hdev;
	int err;

	consys_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6853-consys");
	if (consys_np) {
		if (of_device_is_available(consys_np) && !mtk_consys_is_ready()) {
			of_node_put(consys_np);
			return -EPROBE_DEFER;
		}
		of_node_put(consys_np);
	}

	bdev = devm_kzalloc(&serdev->dev, sizeof(*bdev), GFP_KERNEL);
	if (!bdev)
		return -ENOMEM;

	bdev->data = of_device_get_match_data(&serdev->dev);
	if (!bdev->data)
		return -ENODEV;

	bdev->serdev = serdev;
	serdev_device_set_drvdata(serdev, bdev);

	serdev_device_set_client_ops(serdev, &btmtkuart_client_ops);

	err = btmtkuart_parse_dt(serdev);
	if (err < 0)
		return err;

	INIT_WORK(&bdev->tx_work, btmtkuart_tx_work);
	skb_queue_head_init(&bdev->txq);
	mutex_init(&bdev->transport_lock);
	mutex_init(&bdev->wmt_lock);
	mutex_init(&bdev->tx_mutex);
	spin_lock_init(&bdev->tx_wire_lock);
	spin_lock_init(&bdev->gps_rx_lock);

	/* Initialize and register HCI device */
	hdev = hci_alloc_dev();
	if (!hdev) {
		dev_err(&serdev->dev, "Can't allocate HCI device\n");
		return -ENOMEM;
	}

	bdev->hdev = hdev;
	bdev->hu.hdev = hdev;

	hdev->bus = HCI_UART;
	hci_set_drvdata(hdev, bdev);

	hdev->open     = btmtkuart_open;
	hdev->close    = btmtkuart_close;
	hdev->flush    = btmtkuart_flush;
	hdev->setup    = btmtkuart_setup;
	hdev->shutdown = btmtkuart_shutdown;
	hdev->send     = btmtkuart_send_frame;
	hdev->set_bdaddr = btmtk_set_bdaddr;
	SET_HCIDEV_DEV(hdev, &serdev->dev);

	hdev->manufacturer = 70;
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);

	if (btmtkuart_is_standalone(bdev)) {
		err = clk_prepare_enable(bdev->osc);
		if (err < 0)
			goto err_hci_free_dev;

		if (bdev->boot) {
			gpiod_set_value_cansleep(bdev->boot, 1);
		} else {
			/* Switch to the specific pin state for the booting
			 * requires.
			 */
			pinctrl_select_state(bdev->pinctrl, bdev->pins_boot);
		}

		/* Power on */
		err = regulator_enable(bdev->vcc);
		if (err < 0)
			goto err_clk_disable_unprepare;

		/* Reset if the reset-gpios is available otherwise the board
		 * -level design should be guaranteed.
		 */
		if (bdev->reset) {
			gpiod_set_value_cansleep(bdev->reset, 1);
			usleep_range(1000, 2000);
			gpiod_set_value_cansleep(bdev->reset, 0);
		}

		/* Wait some time until device got ready and switch to the pin
		 * mode the device requires for UART transfers.
		 */
		msleep(50);

		if (bdev->boot)
			devm_gpiod_put(&serdev->dev, bdev->boot);

		pinctrl_select_state(bdev->pinctrl, bdev->pins_runtime);

		/* A standalone device doesn't depends on power domain on SoC,
		 * so mark it as no callbacks.
		 */
		pm_runtime_no_callbacks(&serdev->dev);

		set_bit(BTMTKUART_REQUIRED_WAKEUP, &bdev->tx_state);
	}

	err = hci_register_dev(hdev);
	if (err < 0) {
		dev_err(&serdev->dev, "Can't register HCI device\n");
		goto err_regulator_disable;
	}

	if (btmtkuart_is_builtin_soc(bdev)) {
		mutex_lock(&mtk_stp_dev_lock);
		g_soc_bdev = bdev;
		mutex_unlock(&mtk_stp_dev_lock);
	}

	return 0;

err_regulator_disable:
	if (btmtkuart_is_standalone(bdev))
		regulator_disable(bdev->vcc);
err_clk_disable_unprepare:
	if (btmtkuart_is_standalone(bdev))
		clk_disable_unprepare(bdev->osc);
err_hci_free_dev:
	hci_free_dev(hdev);

	return err;
}

static void btmtkuart_remove(struct serdev_device *serdev)
{
	struct btmtkuart_dev *bdev = serdev_device_get_drvdata(serdev);
	struct hci_dev *hdev = bdev->hdev;

	if (btmtkuart_is_builtin_soc(bdev)) {
		mutex_lock(&mtk_stp_dev_lock);
		if (g_soc_bdev == bdev)
			g_soc_bdev = NULL;
		mutex_unlock(&mtk_stp_dev_lock);
	}

	if (btmtkuart_is_standalone(bdev)) {
		regulator_disable(bdev->vcc);
		clk_disable_unprepare(bdev->osc);
	}

	hci_unregister_dev(hdev);
	hci_free_dev(hdev);
}

static struct btmtkuart_dev *mtk_stp_get_bdev(void)
{
	struct btmtkuart_dev *bdev;

	mutex_lock(&mtk_stp_dev_lock);
	bdev = g_soc_bdev;
	mutex_unlock(&mtk_stp_dev_lock);
	return bdev;
}

bool mtk_stp_is_ready(void)
{
	return mtk_stp_get_bdev() != NULL;
}
EXPORT_SYMBOL_GPL(mtk_stp_is_ready);

int mtk_stp_gps_register_rx_cb(mtk_stp_rx_cb_t cb, void *priv)
{
	struct btmtkuart_dev *bdev = mtk_stp_get_bdev();
	unsigned long flags;

	if (!bdev)
		return -ENODEV;

	spin_lock_irqsave(&bdev->gps_rx_lock, flags);
	bdev->gps_rx_cb = cb;
	bdev->gps_rx_priv = priv;
	spin_unlock_irqrestore(&bdev->gps_rx_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_stp_gps_register_rx_cb);

int mtk_stp_gps_power_ctrl(bool on)
{
	struct btmtkuart_dev *bdev = mtk_stp_get_bdev();
	struct btmtk_hci_wmt_params wmt_params;
	u32 status = BTMTK_WMT_INVALID;
	u8 param = on ? 1 : 0;
	int err = 0;

	if (!bdev)
		return -ENODEV;

	mutex_lock(&bdev->transport_lock);

	if (on) {
		if (bdev->gps_active)
			goto out;

		err = btmtkuart_transport_get(bdev);
		if (err < 0)
			goto out;

		if (!bdev->bootstrapped) {
			err = btmtkuart_mt6853_bootstrap(bdev->hdev);
			if (err < 0) {
				bt_dev_err(bdev->hdev, "GPS bootstrap failed (%d)", err);
				btmtkuart_transport_put(bdev);
				goto out;
			}
		}

		err = mtk_consys_gps_lna_ctrl(true);
		if (err < 0)
			bt_dev_warn(bdev->hdev, "GPS LNA on failed (%d)", err);

		err = btmtkuart_wmt_host_awake(bdev->hdev);
		if (err < 0)
			bt_dev_warn(bdev->hdev, "GPS HOST_AWAKE failed (%d)", err);

		wmt_params.op = BTMTK_WMT_FUNC_CTRL;
		wmt_params.flag = 2; /* WMTDRV_TYPE_GPS */
		wmt_params.dlen = sizeof(param);
		wmt_params.data = &param;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(bdev->hdev, &wmt_params);
		if (err < 0 || status != BTMTK_WMT_ON_DONE) {
			bt_dev_err(bdev->hdev,
				   "GPS func ON failed (err=%d status=%u)",
				   err, status);
			mtk_consys_gps_lna_ctrl(false);
			btmtkuart_transport_put(bdev);
			if (!err)
				err = -EIO;
			goto out;
		}

		bdev->gps_active = true;
		bt_dev_info(bdev->hdev, "CONNSYS GPS function enabled");
	} else {
		if (!bdev->gps_active)
			goto out;

		btmtkuart_wmt_host_awake(bdev->hdev);

		wmt_params.op = BTMTK_WMT_FUNC_CTRL;
		wmt_params.flag = 2; /* WMTDRV_TYPE_GPS */
		wmt_params.dlen = sizeof(param);
		wmt_params.data = &param;
		wmt_params.status = &status;

		err = mtk_hci_wmt_sync(bdev->hdev, &wmt_params);
		if (err < 0)
			bt_dev_warn(bdev->hdev, "GPS func OFF failed (%d)", err);
		else
			bt_dev_info(bdev->hdev, "CONNSYS GPS function disabled (status=%u)",
				    status);

		mtk_consys_gps_lna_ctrl(false);
		bdev->gps_active = false;
		btmtkuart_transport_put(bdev);
	}

out:
	mutex_unlock(&bdev->transport_lock);
	return err;
}
EXPORT_SYMBOL_GPL(mtk_stp_gps_power_ctrl);

int mtk_stp_gps_send(const u8 *data, size_t len)
{
	struct btmtkuart_dev *bdev = mtk_stp_get_bdev();
	size_t sent = 0;
	int err;

	if (!bdev || !READ_ONCE(bdev->gps_active))
		return -ENODEV;
	if (!data || !len)
		return 0;

	while (sent < len) {
		size_t chunk = min_t(size_t, len - sent, 1024);

		err = btmtkuart_stp_tx_frame(bdev, 2, data + sent, chunk);
		if (err < 0)
			return sent ? (int)sent : err;
		sent += chunk;
	}

	return (int)sent;
}
EXPORT_SYMBOL_GPL(mtk_stp_gps_send);

int mtk_stp_gps_fwctl(const u8 *tx_buf, u32 tx_len, u8 *rx_buf, u32 rx_max,
		      u32 *rx_len)
{
	struct btmtkuart_dev *bdev = mtk_stp_get_bdev();
	u8 frame[4 + 128];
	u32 resp_len;
	int err;

	if (!bdev || !READ_ONCE(bdev->gps_active))
		return -ENODEV;
	if (!tx_buf || !tx_len || tx_len > 128 || !rx_buf || !rx_max || !rx_len)
		return -EINVAL;

	/* Wake MCU before taking wmt_lock (HOST_AWAKE acquires wmt_lock). */
	btmtkuart_wmt_host_awake(bdev->hdev);

	frame[0] = 0x01;
	frame[1] = 0x32; /* WMT_GPS_MCU_CTRL_CMD (4-byte header, no flag byte) */
	frame[2] = tx_len & 0xff;
	frame[3] = (tx_len >> 8) & 0xff;
	memcpy(frame + 4, tx_buf, tx_len);

	mutex_lock(&bdev->wmt_lock);

	mtk_consys_btif_wakeup();

	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;
	set_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);

	err = btmtkuart_stp_tx_frame(bdev, 4, frame, 4 + tx_len);
	if (err < 0) {
		clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);
		goto out_unlock;
	}

	err = wait_on_bit_timeout(&bdev->tx_state, BTMTKUART_TX_WAIT_VND_EVT,
				  TASK_INTERRUPTIBLE, HCI_INIT_TIMEOUT);
	if (err == -EINTR) {
		clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);
		goto out_unlock;
	}
	if (err) {
		bt_dev_err(bdev->hdev, "GPS fwctl (op 0x32) timed out");
		clear_bit(BTMTKUART_TX_WAIT_VND_EVT, &bdev->tx_state);
		err = -ETIMEDOUT;
		goto out_unlock;
	}

	if (!bdev->evt_skb || bdev->evt_skb->len < 4) {
		bt_dev_err(bdev->hdev, "GPS fwctl event too short (%u)",
			   bdev->evt_skb ? bdev->evt_skb->len : 0);
		err = -EPROTO;
		goto out_unlock;
	}

	if (bdev->evt_skb->data[0] != 0x02 || bdev->evt_skb->data[1] != 0x32) {
		bt_dev_err(bdev->hdev,
			   "GPS fwctl unexpected evt dir=0x%02x op=0x%02x len=%u",
			   bdev->evt_skb->data[0], bdev->evt_skb->data[1],
			   bdev->evt_skb->len);
		err = -EIO;
		goto out_unlock;
	}

	resp_len = get_unaligned_le16(bdev->evt_skb->data + 2);
	if (bdev->evt_skb->len < 4 + resp_len) {
		bt_dev_err(bdev->hdev, "GPS fwctl truncated evt (%u < %u)",
			   bdev->evt_skb->len, 4 + resp_len);
		err = -EPROTO;
		goto out_unlock;
	}

	memcpy(rx_buf, bdev->evt_skb->data + 4, min(resp_len, rx_max));
	*rx_len = resp_len;
	err = 0;

out_unlock:
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;
	mutex_unlock(&bdev->wmt_lock);
	return err;
}
EXPORT_SYMBOL_GPL(mtk_stp_gps_fwctl);

int mtk_stp_get_ic_info(u32 *hw_ver, u32 *fw_ver)
{
	struct btmtkuart_dev *bdev = mtk_stp_get_bdev();

	if (!bdev)
		return -ENODEV;

	if (hw_ver)
		*hw_ver = bdev->ic_hw_ver;
	if (fw_ver)
		*fw_ver = bdev->ic_fw_ver;

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_stp_get_ic_info);

#define FIRMWARE_MT6853 "mediatek/mt6853/soc2_0_patch_mcu_3c_1_hdr.bin"

static const struct btmtkuart_data mt6853_data __maybe_unused = {
	.fwname = FIRMWARE_MT6853,
};

static const struct btmtkuart_data mt7622_data __maybe_unused = {
	.fwname = FIRMWARE_MT7622,
};

static const struct btmtkuart_data mt7663_data __maybe_unused = {
	.flags = BTMTKUART_FLAG_STANDALONE_HW,
	.fwname = FIRMWARE_MT7663,
};

static const struct btmtkuart_data mt7668_data __maybe_unused = {
	.flags = BTMTKUART_FLAG_STANDALONE_HW,
	.fwname = FIRMWARE_MT7668,
};

#ifdef CONFIG_OF
static const struct of_device_id mtk_of_match_table[] = {
	{ .compatible = "mediatek,mt6853-bluetooth", .data = &mt6853_data},
	{ .compatible = "mediatek,mt7622-bluetooth", .data = &mt7622_data},
	{ .compatible = "mediatek,mt7663u-bluetooth", .data = &mt7663_data},
	{ .compatible = "mediatek,mt7668u-bluetooth", .data = &mt7668_data},
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_of_match_table);
#endif

static struct serdev_device_driver btmtkuart_driver = {
	.probe = btmtkuart_probe,
	.remove = btmtkuart_remove,
	.driver = {
		.name = "btmtkuart",
		.of_match_table = of_match_ptr(mtk_of_match_table),
	},
};

module_serdev_device_driver(btmtkuart_driver);

MODULE_AUTHOR("Sean Wang <sean.wang@mediatek.com>");
MODULE_DESCRIPTION("MediaTek Bluetooth Serial driver ver " VERSION);
MODULE_VERSION(VERSION);
MODULE_LICENSE("GPL");
