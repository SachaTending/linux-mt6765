/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek CONSYS STP (Serial Transport Protocol) host/client interface.
 *
 * A "host" owns the physical link to CONSYS (BTIF, UART, SDIO, ...).  Clients
 * are channels on that link (WMT, BT, FM, GPS).  The hub is a platform device
 * that binds DT child nodes to STP client devices on the "stp" bus.
 *
 * This is a generic framework only: it does not implement the on-wire STP
 * framing or any particular transport.  The transport registers a stp_host
 * and feeds complete payloads in with stp_host_rx().
 */
#ifndef _LINUX_STP_H
#define _LINUX_STP_H

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/types.h>

/* Channel numbers from ENUM_WMTDRV_TYPE_T in vendor wmt_exp.h. */
#define STP_CHAN_BT		0
#define STP_CHAN_FM		1
#define STP_CHAN_GPS		2
#define STP_CHAN_WIFI		3
#define STP_CHAN_WMT		4

enum stp_event {
	STP_EVENT_LINK_UP,
	STP_EVENT_LINK_DOWN,
	STP_EVENT_RESET,
};

struct stp_host;
struct stp_client;

struct stp_host_ops {
	int  (*open)(struct stp_host *host);
	void (*close)(struct stp_host *host);
	int  (*xmit)(struct stp_host *host, u8 chan,
		     const void *buf, size_t len);
	/* Optional: nudge RX/drain while waiting for a response. */
	void (*poll)(struct stp_host *host);
	/* Optional: dump transport state to kernel log (for WMT timeout debug). */
	void (*dump)(struct stp_host *host);
};

struct stp_client_ops {
	int  (*rx)(struct stp_client *cl, const void *buf, size_t len);
	void (*event)(struct stp_client *cl, enum stp_event ev);
};

struct stp_host {
	struct device *dev;
	const struct stp_host_ops *ops;
	struct list_head node;
	struct list_head clients;
	struct mutex lock;
	struct completion ready;	/* completed after hub calls ops->open() */
	void *priv;
};

struct stp_client {
	struct device dev;
	struct list_head node;		/* host->clients */
	struct list_head hub_node;	/* stp_hub->clients */
	struct list_head snap_node;	/* transient callback snapshot */
	u8 chan;
	struct stp_host *host;
	const struct stp_client_ops *client_ops;
	void *priv;
};

struct stp_driver {
	struct device_driver driver;
	const struct of_device_id *of_match_table;
	int  (*probe)(struct stp_client *cl);
	void (*remove)(struct stp_client *cl);
};

/* Host side, implemented by transport drivers. */
int stp_host_register(struct stp_host *host);
void stp_host_unregister(struct stp_host *host);
struct stp_host *stp_host_get_by_node(const struct device_node *np);
int stp_host_rx(struct stp_host *host, u8 chan, const void *buf, size_t len);
void stp_host_event(struct stp_host *host, enum stp_event ev);

/* Client side, implemented by STP client drivers. */
int stp_client_send(struct stp_client *cl, const void *buf, size_t len);

/* Shared WMT command engine on STP_CHAN_WMT.  Commands are serialised and
 * the matching event payload (or its first *resp_len bytes) is returned.
 */
int stp_wmt_cmd(struct stp_host *host, const void *cmd, size_t cmd_len,
		u8 expect_opcode, void *resp, size_t *resp_len,
		unsigned int timeout_ms);

/* Convenience wrapper: FUNC_CTRL(drv, on) == 0 on status-0 acknowledgement. */
int stp_wmt_func_ctrl(struct stp_host *host, u8 drv, u8 on);

/* Bus, used by the DT hub. */
int stp_driver_register(struct stp_driver *drv);
void stp_driver_unregister(struct stp_driver *drv);
struct stp_client *stp_client_create(struct device *parent,
				     struct device_node *np,
				     struct stp_host *host, u8 chan);
void stp_client_destroy(struct stp_client *cl);

#define to_stp_client(d) container_of(d, struct stp_client, dev)
#define to_stp_driver(d) container_of(d, struct stp_driver, driver)

#endif /* _LINUX_STP_H */
