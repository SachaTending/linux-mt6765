// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek CONSYS Bluetooth HCI driver over STP channel 0 ("BlueZ mode").
 *
 * [CODE] The vendor /dev/stpbt path uses STP channel 0 with H4-shaped
 * payloads and explicitly calls mtk_wcn_stp_set_bluez(0), i.e. it keeps BT
 * frames in the STP RX queue for a chardev reader.  Vendor STP also has a
 * legacy "bluez" flag (STP_BLUE_Z) which bypasses that queue and hands the
 * payload straight to mtk_wcn_sys_if_rx() -> hci_stp.  No hci_stp driver and
 * no mtk_wcn_stp_register_if_rx() caller exist in either the local tree or
 * 99-blossom @ 25553381, so that legacy route is dead code there.
 *
 * This driver implements the same idea directly on our STP bus: it binds as
 * an stp_client on channel 0, registers an hci_dev and passes H4 frames
 * between BlueZ and CONSYS without any /dev/stpbt intermediate.  BT function
 * power-on is done with WMT FUNC_CTRL(BT,1) on channel 4 in hdev->open().
 *
 * H4 packet type is the first payload byte, exactly as on the vendor path.
 */
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/stp.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "stp_wmt.h"

#define WMT_DRV_BT		0
#define BT_ACK_TIMEOUT_MS	2000

struct stp_bt {
	struct stp_client *cl;
	struct hci_dev *hdev;
};

static int stp_bt_open(struct hci_dev *hdev)
{
	struct stp_bt *bt = hci_get_drvdata(hdev);
	unsigned long timeout;
	int ret;

	/* BlueZ can open hci0 before the STP hub has opened the real host
	 * (and before consys-init finished the ROM patch).  Wait for the link
	 * instead of firing FUNC_CTRL into a closed transport (-ENODEV).
	 */
	if (bt->cl->host) {
		timeout = wait_for_completion_timeout(&bt->cl->host->ready,
						      msecs_to_jiffies(5000));
		if (!timeout) {
			bt_err("STP host not ready, BT power-on deferred\n");
			return -ENODEV;
		}
	}

	/* Vendor BT_open(): mtk_wcn_wmt_func_on(WMTDRV_TYPE_BT).  Our STP
	 * delivery to hci_recv_frame() is the equivalent of bluez mode.
	 */
	ret = stp_wmt_func_ctrl(bt->cl->host, WMT_DRV_BT, 1);
	if (ret)
		bt_err("WMT FUNC_CTRL(BT,1) failed: %d\n", ret);
	return ret;
}

static int stp_bt_close(struct hci_dev *hdev)
{
	struct stp_bt *bt = hci_get_drvdata(hdev);

	return stp_wmt_func_ctrl(bt->cl->host, WMT_DRV_BT, 0);
}

static int stp_bt_flush(struct hci_dev *hdev)
{
	/* RX is delivered synchronously from the STP host, nothing queued. */
	return 0;
}

static int stp_bt_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct stp_bt *bt = hci_get_drvdata(hdev);
	u8 *ptr;
	int ret;

	if (!bt || !bt->cl)
		return -ENODEV;

	/* H4: prepend packet type, send the whole frame as one STP payload. */
	ptr = skb_push(skb, 1);
	*ptr = hci_skb_pkt_type(skb);
	ret = stp_client_send(bt->cl, ptr, skb->len);
	skb_pull(skb, 1);

	kfree_skb(skb);
	return ret;
}

static int stp_bt_rx(struct stp_client *cl, const void *buf, size_t len)
{
	struct stp_bt *bt = cl->priv;
	struct sk_buff *skb;
	u8 type;

	if (!bt || !bt->hdev || len < 1)
		return 0;

	type = ((const u8 *)buf)[0];
	if (type < HCI_COMMAND_PKT || type > HCI_ISODATA_PKT)
		return -EINVAL;

	skb = bt_skb_alloc(len - 1, GFP_ATOMIC);
	if (!skb)
		return -ENOMEM;

	hci_skb_pkt_type(skb) = type;
	skb_put_data(skb, buf + 1, len - 1);
	return hci_recv_frame(bt->hdev, skb);
}

static void stp_bt_event(struct stp_client *cl, enum stp_event ev)
{
	struct stp_bt *bt = cl->priv;

	if (!bt || !bt->hdev)
		return;

	if (ev == STP_EVENT_LINK_DOWN)
		hci_dev_close(bt->hdev->id);
}

static const struct stp_client_ops stp_bt_client_ops = {
	.rx	= stp_bt_rx,
	.event	= stp_bt_event,
};

static int stp_bt_probe(struct stp_client *cl)
{
	struct stp_bt *bt;
	struct hci_dev *hdev;
	int ret;

	if (cl->chan != STP_CHAN_BT)
		return -ENODEV;

	bt = kzalloc(sizeof(*bt), GFP_KERNEL);
	if (!bt)
		return -ENOMEM;

	hdev = hci_alloc_dev();
	if (!hdev) {
		kfree(bt);
		return -ENOMEM;
	}

	bt->cl = cl;
	bt->hdev = hdev;
	cl->priv = bt;
	cl->client_ops = &stp_bt_client_ops;

	hci_set_drvdata(hdev, bt);
	hdev->bus = HCI_UART;
	hdev->open = stp_bt_open;
	hdev->close = stp_bt_close;
	hdev->flush = stp_bt_flush;
	hdev->send = stp_bt_send_frame;

	ret = hci_register_dev(hdev);
	if (ret) {
		dev_err(&cl->dev, "hci_register_dev failed: %d\n", ret);
		cl->client_ops = NULL;
		cl->priv = NULL;
		hci_free_dev(hdev);
		kfree(bt);
		return ret;
	}

	dev_info(&cl->dev, "STP BT/HCI registered on channel %u (%s)\n",
		 cl->chan, hdev->name);
	return 0;
}

static void stp_bt_remove(struct stp_client *cl)
{
	struct stp_bt *bt = cl->priv;

	if (!bt)
		return;

	cl->client_ops = NULL;
	cl->priv = NULL;

	hci_unregister_dev(bt->hdev);
	hci_free_dev(bt->hdev);
	kfree(bt);
}

static const struct of_device_id stp_bt_match[] = {
	{ .compatible = "stp-client,bt" },
	{ },
};
MODULE_DEVICE_TABLE(of, stp_bt_match);

static struct stp_driver stp_bt_driver = {
	.probe		= stp_bt_probe,
	.remove		= stp_bt_remove,
	.of_match_table	= stp_bt_match,
	.driver		= {
		.name	= "stp-bt",
	},
};

static int __init stp_bt_init(void)
{
	return stp_driver_register(&stp_bt_driver);
}
module_init(stp_bt_init);

static void __exit stp_bt_exit(void)
{
	stp_driver_unregister(&stp_bt_driver);
}
module_exit(stp_bt_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek CONSYS Bluetooth HCI driver over STP BlueZ mode");
