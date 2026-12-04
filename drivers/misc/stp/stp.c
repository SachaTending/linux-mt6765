// SPDX-License-Identifier: GPL-2.0
/*
 * STP bus, host registry and DT hub for MT6765 CONSYS.
 *
 * The host is the transport (BTIF/UART/SDIO) and is responsible for framing.
 * Clients are the channels (WMT/BT/FM/GPS) and only see payloads.
 */
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/string.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/stp.h>

#include "stp_wmt.h"

static LIST_HEAD(stp_hosts);
static DEFINE_MUTEX(stp_hosts_lock);

int stp_host_register(struct stp_host *host)
{
	if (!host || !host->dev || !host->ops)
		return -EINVAL;

	mutex_init(&host->lock);
	INIT_LIST_HEAD(&host->clients);
	init_completion(&host->ready);

	mutex_lock(&stp_hosts_lock);
	list_add_tail(&host->node, &stp_hosts);
	mutex_unlock(&stp_hosts_lock);

	dev_info(host->dev, "STP host registered\n");
	return 0;
}
EXPORT_SYMBOL_GPL(stp_host_register);

void stp_host_unregister(struct stp_host *host)
{
	if (!host)
		return;

	mutex_lock(&stp_hosts_lock);
	list_del_init(&host->node);
	mutex_unlock(&stp_hosts_lock);

	if (host->ops->close)
		host->ops->close(host);

	dev_info(host->dev, "STP host unregistered\n");
}
EXPORT_SYMBOL_GPL(stp_host_unregister);

struct stp_host *stp_host_get_by_node(const struct device_node *np)
{
	struct stp_host *host;

	if (!np)
		return NULL;

	mutex_lock(&stp_hosts_lock);
	list_for_each_entry(host, &stp_hosts, node) {
		if (host->dev->of_node == np) {
			mutex_unlock(&stp_hosts_lock);
			return host;
		}
	}
	mutex_unlock(&stp_hosts_lock);
	return NULL;
}
EXPORT_SYMBOL_GPL(stp_host_get_by_node);

/* Minimal shared WMT command engine.  Vendor WMT serialises commands on
 * channel 4, so a single completion is enough here.  Events are mirrored to
 * all channel-4 clients below, so the helper never steals a client's event.
 */
#define STP_WMT_RESP_MAX	64

static DEFINE_MUTEX(stp_wmt_lock);
static DECLARE_COMPLETION(stp_wmt_done);
static u8 stp_wmt_resp[STP_WMT_RESP_MAX];
static size_t stp_wmt_resp_len;
static u8 stp_wmt_expect;
static bool stp_wmt_waiting;
static struct stp_host *stp_wmt_wait_host;

static void stp_wmt_notify(struct stp_host *host, const void *buf, size_t len)
{
	const struct wmt_pkt *pkt = buf;

	if (len < WMT_HDR_LEN || pkt->type != WMT_PKT_TYPE_EVENT)
		return;

	/* The loopback hub and the real BTIF hub both emit channel-4 events;
	 * never let one satisfy the other's pending command. */
	if (!stp_wmt_waiting || host != stp_wmt_wait_host) {
		pr_crit_ratelimited("STP-WMT: drop event opcode=0x%02x len=%zu waiting=%d host=%d\n",
				    pkt->opcode, len, stp_wmt_waiting,
				    host == stp_wmt_wait_host);
		return;
	}
	if (stp_wmt_expect && pkt->opcode != stp_wmt_expect) {
		pr_crit_ratelimited("STP-WMT: ignore event opcode=0x%02x expect=0x%02x\n",
				    pkt->opcode, stp_wmt_expect);
		return;
	}

	stp_wmt_resp_len = min_t(size_t, len, sizeof(stp_wmt_resp));
	memcpy(stp_wmt_resp, buf, stp_wmt_resp_len);
	pr_crit("STP-WMT: matched opcode=0x%02x len=%zu\n",
		pkt->opcode, len);
	complete(&stp_wmt_done);
}

int stp_wmt_cmd(struct stp_host *host, const void *cmd, size_t cmd_len,
		u8 expect_opcode, void *resp, size_t *resp_len,
		unsigned int timeout_ms)
{
	unsigned long timeout;
	int ret;

	if (!host || !host->ops || !host->ops->xmit || !cmd || !cmd_len)
		return -EINVAL;

	mutex_lock(&stp_wmt_lock);
	reinit_completion(&stp_wmt_done);
	memset(stp_wmt_resp, 0, sizeof(stp_wmt_resp));
	stp_wmt_resp_len = 0;
	stp_wmt_expect = expect_opcode;
	stp_wmt_wait_host = host;
	stp_wmt_waiting = true;

	ret = host->ops->xmit(host, STP_CHAN_WMT, cmd, cmd_len);
	/* Transports return the number of bytes accepted; only negatives are
	 * errors here. */
	if (ret < 0)
		goto out;
	ret = 0;

	{
		unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
		unsigned long poll_at = jiffies + msecs_to_jiffies(50);
		bool done = false;

		while (time_before(jiffies, deadline)) {
			timeout = wait_for_completion_timeout(&stp_wmt_done,
							      msecs_to_jiffies(10));
			if (timeout) {
				done = true;
				break;
			}
			/* Sparse nudge: once early, then every ~1s; avoid flooding
			 * FW/STP with dummy frames during an 8s wait. */
			if (time_after_eq(jiffies, poll_at)) {
				if (host->ops->poll)
					host->ops->poll(host);
				poll_at = jiffies + msecs_to_jiffies(1000);
			}
		}
		if (!done) {
			pr_err_ratelimited("STP-WMT: cmd opcode=0x%02x len=%zu timed out\n",
					   cmd_len >= 2 ? ((const u8 *)cmd)[1] : 0xff,
					   cmd_len);
			if (host->ops->dump)
				host->ops->dump(host);
			ret = -ETIMEDOUT;
			goto out;
		}
	}

	if (resp && resp_len) {
		size_t copy = min_t(size_t, stp_wmt_resp_len, *resp_len);

		memcpy(resp, stp_wmt_resp, copy);
		*resp_len = copy;
	}

out:
	stp_wmt_waiting = false;
	stp_wmt_wait_host = NULL;
	mutex_unlock(&stp_wmt_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(stp_wmt_cmd);

int stp_wmt_func_ctrl(struct stp_host *host, u8 drv, u8 on)
{
	u8 cmd[WMT_HDR_LEN + WMT_FUNC_CTRL_PARAM_LEN] = {
		WMT_PKT_TYPE_CMD, WMT_OPCODE_FUNC_CTRL,
		WMT_FUNC_CTRL_PARAM_LEN, 0, drv, on
	};
	u8 resp[WMT_HDR_LEN + WMT_STS_LEN];
	size_t rlen = sizeof(resp);
	int ret;

	ret = stp_wmt_cmd(host, cmd, sizeof(cmd), WMT_OPCODE_FUNC_CTRL,
			  resp, &rlen, 12000);
	if (ret)
		return ret;
	if (rlen < WMT_HDR_LEN + WMT_STS_LEN)
		return -EIO;
	return resp[WMT_HDR_LEN] ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(stp_wmt_func_ctrl);

int stp_host_rx(struct stp_host *host, u8 chan, const void *buf, size_t len)
{
	struct stp_client *cl, *dst = NULL;
	const struct stp_client_ops *ops = NULL;
	int ret = -ENODEV;

	if (chan == STP_CHAN_WMT)
		stp_wmt_notify(host, buf, len);

	mutex_lock(&host->lock);
	list_for_each_entry(cl, &host->clients, node) {
		if (cl->chan != chan || !cl->client_ops ||
		    !cl->client_ops->rx)
			continue;
		dst = cl;
		ops = cl->client_ops;
		get_device(&cl->dev);
		break;
	}
	mutex_unlock(&host->lock);

	/* Never call into a client with the host lock held: clients may send. */
	if (dst) {
		ret = ops->rx(dst, buf, len);
		put_device(&dst->dev);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(stp_host_rx);

void stp_host_event(struct stp_host *host, enum stp_event ev)
{
	struct stp_client *cl, *tmp;
	LIST_HEAD(snapshot);

	mutex_lock(&host->lock);
	list_for_each_entry(cl, &host->clients, node) {
		get_device(&cl->dev);
		list_add_tail(&cl->snap_node, &snapshot);
	}
	mutex_unlock(&host->lock);

	list_for_each_entry_safe(cl, tmp, &snapshot, snap_node) {
		if (cl->client_ops && cl->client_ops->event)
			cl->client_ops->event(cl, ev);
		list_del_init(&cl->snap_node);
		put_device(&cl->dev);
	}
}
EXPORT_SYMBOL_GPL(stp_host_event);

int stp_client_send(struct stp_client *cl, const void *buf, size_t len)
{
	if (!cl || !cl->host || !cl->host->ops->xmit)
		return -ENODEV;

	/* No host lock here: transports may call stp_host_rx() from xmit(). */
	return cl->host->ops->xmit(cl->host, cl->chan, buf, len);
}
EXPORT_SYMBOL_GPL(stp_client_send);

static int stp_bus_match(struct device *dev, const struct device_driver *drv)
{
	struct stp_driver *sdrv = to_stp_driver(drv);

	if (!sdrv->of_match_table)
		return 0;
	return of_match_device(sdrv->of_match_table, dev) != NULL;
}

static int stp_bus_probe(struct device *dev)
{
	struct stp_driver *sdrv = to_stp_driver(dev->driver);
	struct stp_client *cl = to_stp_client(dev);

	return sdrv->probe ? sdrv->probe(cl) : -ENODEV;
}

static void stp_bus_remove(struct device *dev)
{
	struct stp_driver *sdrv = to_stp_driver(dev->driver);
	struct stp_client *cl = to_stp_client(dev);

	if (sdrv->remove)
		sdrv->remove(cl);
}

static struct bus_type stp_bus = {
	.name		= "stp",
	.match		= stp_bus_match,
	.probe		= stp_bus_probe,
	.remove		= stp_bus_remove,
};

int stp_driver_register(struct stp_driver *drv)
{
	if (!drv)
		return -EINVAL;

	drv->driver.bus = &stp_bus;
	drv->driver.of_match_table = drv->of_match_table;
	return driver_register(&drv->driver);
}
EXPORT_SYMBOL_GPL(stp_driver_register);

void stp_driver_unregister(struct stp_driver *drv)
{
	if (drv)
		driver_unregister(&drv->driver);
}
EXPORT_SYMBOL_GPL(stp_driver_unregister);

static void stp_client_release(struct device *dev)
{
	kfree(to_stp_client(dev));
}

struct stp_client *stp_client_create(struct device *parent,
				     struct device_node *np,
				     struct stp_host *host, u8 chan)
{
	struct stp_client *cl;
	int ret;

	if (!parent || !np || !host)
		return ERR_PTR(-EINVAL);

	cl = kzalloc(sizeof(*cl), GFP_KERNEL);
	if (!cl)
		return ERR_PTR(-ENOMEM);

	cl->chan = chan;
	cl->host = host;
	device_initialize(&cl->dev);
	cl->dev.parent = parent;
	cl->dev.of_node = of_node_get(np);
	cl->dev.bus = &stp_bus;
	cl->dev.release = stp_client_release;
	dev_set_name(&cl->dev, "%s", np->name);

	ret = device_add(&cl->dev);
	if (ret) {
		dev_err(parent, "cannot add STP client %s: %d\n", np->name, ret);
		of_node_put(np);
		put_device(&cl->dev);
		return ERR_PTR(ret);
	}

	INIT_LIST_HEAD(&cl->hub_node);
	INIT_LIST_HEAD(&cl->snap_node);

	mutex_lock(&host->lock);
	list_add_tail(&cl->node, &host->clients);
	mutex_unlock(&host->lock);

	return cl;
}
EXPORT_SYMBOL_GPL(stp_client_create);

void stp_client_destroy(struct stp_client *cl)
{
	if (!cl)
		return;

	mutex_lock(&cl->host->lock);
	list_del_init(&cl->node);
	mutex_unlock(&cl->host->lock);
	list_del_init(&cl->hub_node);
	list_del_init(&cl->snap_node);

	device_unregister(&cl->dev);
}
EXPORT_SYMBOL_GPL(stp_client_destroy);

struct stp_hub {
	struct list_head clients;
	struct stp_host *host;
};

static int stp_hub_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct device_node *host_np, *child;
	struct stp_host *host;
	struct stp_hub *hub;
	struct stp_client *cl;
	int ret = 0;

	hub = devm_kzalloc(&pdev->dev, sizeof(*hub), GFP_KERNEL);
	if (!hub)
		return -ENOMEM;
	INIT_LIST_HEAD(&hub->clients);
	platform_set_drvdata(pdev, hub);

	host_np = of_parse_phandle(np, "stp-host", 0);
	if (!host_np) {
		dev_err(&pdev->dev, "missing stp-host phandle\n");
		return -ENODEV;
	}
	host = stp_host_get_by_node(host_np);
	of_node_put(host_np);
	if (!host) {
		pr_crit("STP: hub deferred, STP host not registered yet\n");
		return -EPROBE_DEFER;
	}
	hub->host = host;

	if (host->ops->open) {
		ret = host->ops->open(host);
		if (ret) {
			if (ret != -EPROBE_DEFER)
				dev_err(&pdev->dev, "STP host open failed: %d\n", ret);
			return ret;
		}
	}

	for_each_available_child_of_node(np, child) {
		u32 chan;

		if (of_property_read_u32(child, "reg", &chan)) {
			dev_warn(&pdev->dev, "%pOF has no reg\n", child);
			continue;
		}

		cl = stp_client_create(&pdev->dev, child, host, (u8)chan);
		if (IS_ERR(cl)) {
			ret = PTR_ERR(cl);
			goto err_clients;
		}
		list_add_tail(&cl->hub_node, &hub->clients);
	}

	/* Clients such as the BT HCI driver may already be open and waiting
	 * for the link before this point. */
	complete(&host->ready);
	stp_host_event(host, STP_EVENT_LINK_UP);
	pr_crit("STP: hub bound to %s\n", dev_name(host->dev));
	return 0;

err_clients:
	{
		struct stp_client *tmp;

		list_for_each_entry_safe(cl, tmp, &hub->clients, hub_node)
			stp_client_destroy(cl);
	}
	if (host->ops->close)
		host->ops->close(host);
	return ret;
}

static void stp_hub_remove(struct platform_device *pdev)
{
	struct stp_hub *hub = platform_get_drvdata(pdev);
	struct stp_client *cl, *tmp;
	struct stp_host *host;

	if (!hub)
		return;

	host = hub->host;
	if (host) {
		stp_host_event(host, STP_EVENT_LINK_DOWN);
		if (host->ops->close)
			host->ops->close(host);
	}

	list_for_each_entry_safe(cl, tmp, &hub->clients, hub_node)
		stp_client_destroy(cl);
}

static const struct of_device_id stp_hub_match[] = {
	{ .compatible = "stp-hub" },
	{ },
};
MODULE_DEVICE_TABLE(of, stp_hub_match);

static struct platform_driver stp_hub_driver = {
	.probe		= stp_hub_probe,
	.remove		= stp_hub_remove,
	.driver		= {
		.name		= "stp-hub",
		.of_match_table	= stp_hub_match,
	},
};

static int __init stp_init(void)
{
	int ret;

	ret = bus_register(&stp_bus);
	if (ret)
		return ret;

	ret = platform_driver_register(&stp_hub_driver);
	if (ret)
		bus_unregister(&stp_bus);
	pr_crit("STP: bus and hub driver ready (%d)\n", ret);
	return ret;
}
subsys_initcall(stp_init);

static void __exit stp_exit(void)
{
	platform_driver_unregister(&stp_hub_driver);
	bus_unregister(&stp_bus);
}
module_exit(stp_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek CONSYS STP host/client framework");
