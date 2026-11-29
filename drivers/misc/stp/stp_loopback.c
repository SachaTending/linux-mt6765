// SPDX-License-Identifier: GPL-2.0
/*
 * Loopback STP host for exercising the bus/hub/client framework without
 * CONSYS hardware.  A frame sent by a client is delivered straight back to
 * the same channel.  This is a test driver, not a CONSYS transport.
 *
 * Exception: WMT FUNC_CTRL commands are answered with a minimal WMT event
 * (status 0), so the basic Wi-Fi client can complete its control sequence
 * even though no real BTIF link exists yet.
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/stp.h>

#include "stp_wmt.h"

static int stp_loopback_xmit(struct stp_host *host, u8 chan,
			     const void *buf, size_t len)
{
	const struct wmt_pkt *pkt = buf;

	if (chan == WMT_DRV_WMT && len >= WMT_HDR_LEN + WMT_FUNC_CTRL_PARAM_LEN &&
	    pkt->type == WMT_PKT_TYPE_CMD &&
	    pkt->opcode == WMT_OPCODE_FUNC_CTRL) {
		u8 event[WMT_HDR_LEN + WMT_STS_LEN] = {
			WMT_PKT_TYPE_EVENT, WMT_OPCODE_FUNC_CTRL,
			WMT_STS_LEN, 0, 0
		};

		return stp_host_rx(host, chan, event, sizeof(event));
	}

	return stp_host_rx(host, chan, buf, len);
}

static const struct stp_host_ops stp_loopback_ops = {
	.xmit = stp_loopback_xmit,
};

static int stp_loopback_probe(struct platform_device *pdev)
{
	struct stp_host *host;

	host = devm_kzalloc(&pdev->dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	host->dev = &pdev->dev;
	host->ops = &stp_loopback_ops;
	platform_set_drvdata(pdev, host);

	return stp_host_register(host);
}

static void stp_loopback_remove(struct platform_device *pdev)
{
	struct stp_host *host = platform_get_drvdata(pdev);

	if (host)
		stp_host_unregister(host);
}

static const struct of_device_id stp_loopback_match[] = {
	{ .compatible = "stp-host,loopback" },
	{ },
};
MODULE_DEVICE_TABLE(of, stp_loopback_match);

static struct platform_driver stp_loopback_driver = {
	.probe		= stp_loopback_probe,
	.remove		= stp_loopback_remove,
	.driver		= {
		.name		= "stp-loopback",
		.of_match_table	= stp_loopback_match,
	},
};

module_platform_driver(stp_loopback_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("STP loopback host (test only)");
