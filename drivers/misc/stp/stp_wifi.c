// SPDX-License-Identifier: GPL-2.0
/*
 * Basic Wi-Fi STP/WMT client for MT6765 CONSYS.
 *
 * This is the control-plane half of Wi-Fi bring-up only.  It checks that
 * consys-init has already brought the hardware out of reset (mcu+0x600 ==
 * 0x1d1e), then sends the two minimal WMT FUNC_CTRL commands over the WMT
 * STP channel (4): WMT on, then Wi-Fi on.  Each command is acknowledged by a
 * WMT event with status 0.
 *
 * It deliberately does NOT touch the AXI HIF, load the Wi-Fi RAM firmware or
 * call into gen4m, so no wiphy/netdev (wlan0) is created.  Replacing the
 * loopback test host with a real BTIF host makes the same client drive real
 * CONSYS firmware.
 */
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/stp.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include "stp_wmt.h"

#define CONSYS_MCU_READY_OFFSET	0x600
#define CONSYS_READY_EXPECTED	0x1d1e
#define WMT_ACK_TIMEOUT_MS	2000
#define CONSYS_READY_RETRY_MS	20
#define CONSYS_READY_RETRIES	150	/* 3 s at 20 ms */

/* Set only after both WMT FUNC_CTRL(WMT,1) and FUNC_CTRL(WIFI,1) were
 * acknowledged.  The AXI firmware loader must not touch WPDMA before the
 * Wi-Fi function is actually on in WMT.
 */
bool stp_wifi_enabled;
EXPORT_SYMBOL_GPL(stp_wifi_enabled);

extern bool consys_init_ready;

struct stp_wifi {
	struct stp_client *cl;
	struct device *dev;
	struct delayed_work work;
	struct completion done;
	void __iomem *mcu;

	u8 last_status;
	bool enabled;
	unsigned int ready_retries;
	unsigned int cmds;
	unsigned int acks;
	unsigned int errors;
};

static int stp_wifi_func_ctrl(struct stp_wifi *w, u8 drv, u8 on)
{
	u8 cmd[WMT_HDR_LEN + WMT_FUNC_CTRL_PARAM_LEN] = {
		WMT_PKT_TYPE_CMD, WMT_OPCODE_FUNC_CTRL,
		WMT_FUNC_CTRL_PARAM_LEN, 0, drv, on
	};
	unsigned long timeout;
	int ret;

	reinit_completion(&w->done);
	ret = stp_client_send(w->cl, cmd, sizeof(cmd));
	if (ret) {
		dev_err(w->dev, "FUNC_CTRL(%u,%u) send failed: %d\n", drv, on, ret);
		return ret;
	}
	w->cmds++;

	timeout = wait_for_completion_timeout(&w->done,
					      msecs_to_jiffies(WMT_ACK_TIMEOUT_MS));
	if (!timeout) {
		dev_err(w->dev, "FUNC_CTRL(%u,%u) no WMT event\n", drv, on);
		return -ETIMEDOUT;
	}
	if (w->last_status) {
		dev_err(w->dev, "FUNC_CTRL(%u,%u) status=%u\n", drv, on,
			w->last_status);
		return -EIO;
	}
	w->acks++;
	dev_info(w->dev, "FUNC_CTRL(%u,%u) acknowledged\n", drv, on);
	return 0;
}

static void stp_wifi_work(struct work_struct *work)
{
	struct stp_wifi *w = container_of(to_delayed_work(work),
					  struct stp_wifi, work);
	int ret;

	/*
	 * consys-init is itself a deferred probe and can be retried after the
	 * STP hub, so LINK_UP may arrive before mcu+0x600 reaches 0x1d1e.
	 * Do not count retries until consys-init has completed; on some boots
	 * ROM patch/FWDL takes longer than the old fixed 3 s window.
	 */
	if (w->mcu && readl(w->mcu + CONSYS_MCU_READY_OFFSET) !=
	    CONSYS_READY_EXPECTED) {
		if (!consys_init_ready)
			w->ready_retries = 0;
		else
			w->ready_retries++;
		if (!consys_init_ready || w->ready_retries < CONSYS_READY_RETRIES) {
			schedule_delayed_work(&w->work,
					      msecs_to_jiffies(CONSYS_READY_RETRY_MS));
			return;
		}
		dev_err(w->dev, "CONSYS not ready: mcu+0x600=0x%08x\n",
			readl(w->mcu + CONSYS_MCU_READY_OFFSET));
		pr_crit("STP-WIFI: CONSYS not ready after %u retries, aborting\n",
			w->ready_retries);
		w->errors++;
		return;
	}

	ret = stp_wifi_func_ctrl(w, WMT_DRV_WMT, 1);
	if (!ret)
		ret = stp_wifi_func_ctrl(w, WMT_DRV_WIFI, 1);
	if (ret) {
		w->errors++;
		stp_wifi_enabled = false;
		pr_crit("STP-WIFI: start failed (%d)\n", ret);
		return;
	}

	w->enabled = true;
	stp_wifi_enabled = true;
	pr_crit("STP-WIFI: control plane up, no netdev registered\n");
}

static int stp_wifi_rx(struct stp_client *cl, const void *buf, size_t len)
{
	struct stp_wifi *w = cl->priv;
	const struct wmt_pkt *pkt = buf;

	if (len < WMT_HDR_LEN || pkt->type != WMT_PKT_TYPE_EVENT ||
	    pkt->opcode != WMT_OPCODE_FUNC_CTRL)
		return 0;			/* unrelated event */
	if (len < WMT_HDR_LEN + WMT_STS_LEN)
		return -EINVAL;

	w->last_status = pkt->param[0];
	complete(&w->done);
	return 0;
}

static void stp_wifi_event(struct stp_client *cl, enum stp_event ev)
{
	struct stp_wifi *w = cl->priv;

	if (!w)
		return;

	if (ev == STP_EVENT_LINK_UP)
		schedule_delayed_work(&w->work, 0);
	else if (ev == STP_EVENT_LINK_DOWN) {
		w->enabled = false;
		stp_wifi_enabled = false;
	}
}

static const struct stp_client_ops stp_wifi_client_ops = {
	.rx	= stp_wifi_rx,
	.event	= stp_wifi_event,
};

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct stp_wifi *w = to_stp_client(dev)->priv;

	if (!w)
		return sysfs_emit(buf, "not-bound\n");
	return sysfs_emit(buf,
			  "enabled=%d channel=%u retries=%u cmds=%u acks=%u errors=%u status=%u\n",
			  w->enabled, w->cl->chan, w->ready_retries,
			  w->cmds, w->acks, w->errors, w->last_status);
}
static DEVICE_ATTR_RO(state);

static int stp_wifi_probe(struct stp_client *cl)
{
	struct device_node *consys_np;
	struct resource res;
	struct stp_wifi *w;
	int ret;

	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;

	w->cl = cl;
	w->dev = &cl->dev;
	cl->priv = w;
	cl->client_ops = &stp_wifi_client_ops;
	init_completion(&w->done);
	INIT_DELAYED_WORK(&w->work, stp_wifi_work);

	/* Optional: only used to verify consys-init already released reset. */
	consys_np = of_parse_phandle(cl->dev.of_node, "consys", 0);
	if (consys_np) {
		if (!of_address_to_resource(consys_np, 0, &res))
			w->mcu = devm_ioremap(w->dev, res.start,
					      resource_size(&res));
		of_node_put(consys_np);
	}

	ret = device_create_file(&cl->dev, &dev_attr_state);
	if (ret) {
		dev_err(w->dev, "cannot create state attribute: %d\n", ret);
		cl->client_ops = NULL;
		cl->priv = NULL;
		kfree(w);
		return ret;
	}

	pr_crit("STP-WIFI: client probed on channel %u, consys=%s\n",
		cl->chan, w->mcu ? "checked" : "not-available");
	return 0;
}

static void stp_wifi_remove(struct stp_client *cl)
{
	struct stp_wifi *w = cl->priv;

	if (!w)
		return;

	cancel_delayed_work_sync(&w->work);
	device_remove_file(&cl->dev, &dev_attr_state);
	cl->client_ops = NULL;
	cl->priv = NULL;
	kfree(w);
}

static const struct of_device_id stp_wifi_match[] = {
	{ .compatible = "stp-client,wifi" },
	{ },
};
MODULE_DEVICE_TABLE(of, stp_wifi_match);

static struct stp_driver stp_wifi_driver = {
	.probe		= stp_wifi_probe,
	.remove		= stp_wifi_remove,
	.of_match_table	= stp_wifi_match,
	.driver		= {
		.name	= "stp-wifi",
	},
};

static int __init stp_wifi_init(void)
{
	return stp_driver_register(&stp_wifi_driver);
}
module_init(stp_wifi_init);

static void __exit stp_wifi_exit(void)
{
	stp_driver_unregister(&stp_wifi_driver);
}
module_exit(stp_wifi_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Minimal Wi-Fi WMT/STP control client (no netdev)");
