// SPDX-License-Identifier: GPL-2.0
/*
 * Raw STP character client.
 *
 * Each DT child of an stp-hub with compatible "stp-client,raw" gets a
 * /dev/stpN node.  write() sends a payload on that client's channel;
 * read() returns one received packet as:
 *
 *   byte 0     channel
 *   bytes 1-2  payload length, little endian
 *   bytes 3..  payload
 *
 * This is deliberately dumb: it does not parse WMT or STP framing.  It is
 * useful for validating the host/hub/client plumbing before real clients
 * (WMT, BT, ...) are ported.
 */
#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/stp.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define STP_RAW_HDR_SIZE	3

struct stp_raw {
	struct stp_client *cl;
	struct cdev cdev;
	struct device *dev;
	struct sk_buff_head rxq;
	wait_queue_head_t wq;
};

static dev_t stp_raw_devt;
static struct class *stp_raw_class;
static atomic_t stp_raw_minor = ATOMIC_INIT(0);

static int stp_raw_open(struct inode *inode, struct file *filp)
{
	filp->private_data = container_of(inode->i_cdev, struct stp_raw, cdev);
	return 0;
}

static ssize_t stp_raw_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *ppos)
{
	struct stp_raw *r = filp->private_data;
	struct sk_buff *skb;
	u8 *hdr;
	u16 len;
	size_t copy;
	int ret;

	if (count < STP_RAW_HDR_SIZE)
		return -EINVAL;

	for (;;) {
		skb = skb_dequeue(&r->rxq);
		if (skb)
			break;
		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(r->wq, !skb_queue_empty(&r->rxq));
		if (ret)
			return ret;
	}

	hdr = skb->data;
	len = hdr[1] | ((u16)hdr[2] << 8);
	copy = min_t(size_t, len, count - STP_RAW_HDR_SIZE);

	if (copy_to_user(buf, hdr, STP_RAW_HDR_SIZE) ||
	    (copy && copy_to_user(buf + STP_RAW_HDR_SIZE, hdr + STP_RAW_HDR_SIZE, copy))) {
		dev_err(r->dev, "short copy to user\n");
		ret = -EFAULT;
	} else {
		ret = STP_RAW_HDR_SIZE + copy;
	}

	kfree_skb(skb);
	return ret;
}

static ssize_t stp_raw_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct stp_raw *r = filp->private_data;
	void *kbuf;
	int ret;

	if (!count || count > 4096)
		return -EINVAL;

	kbuf = kmalloc(count, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	if (copy_from_user(kbuf, buf, count)) {
		kfree(kbuf);
		return -EFAULT;
	}

	ret = stp_client_send(r->cl, kbuf, count);
	kfree(kbuf);
	if (ret)
		return ret;
	return count;
}

static __poll_t stp_raw_poll(struct file *filp, poll_table *wait)
{
	struct stp_raw *r = filp->private_data;
	__poll_t mask = 0;

	poll_wait(filp, &r->wq, wait);
	if (!skb_queue_empty(&r->rxq))
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static const struct file_operations stp_raw_fops = {
	.owner		= THIS_MODULE,
	.open		= stp_raw_open,
	.read		= stp_raw_read,
	.write		= stp_raw_write,
	.poll		= stp_raw_poll,
	.llseek		= noop_llseek,
};

static int stp_raw_rx(struct stp_client *cl, const void *buf, size_t len)
{
	struct stp_raw *r = cl->priv;
	struct sk_buff *skb;
	u8 *p;

	if (!r || len > U16_MAX)
		return -EINVAL;

	skb = alloc_skb(STP_RAW_HDR_SIZE + len, GFP_ATOMIC);
	if (!skb)
		return -ENOMEM;

	p = skb_put(skb, STP_RAW_HDR_SIZE + len);
	p[0] = cl->chan;
	p[1] = len & 0xff;
	p[2] = (len >> 8) & 0xff;
	if (len)
		memcpy(p + STP_RAW_HDR_SIZE, buf, len);

	skb_queue_tail(&r->rxq, skb);
	wake_up_interruptible(&r->wq);
	return 0;
}

static void stp_raw_event(struct stp_client *cl, enum stp_event ev)
{
	struct stp_raw *r = cl->priv;
	struct sk_buff *skb;
	u8 *p;

	if (!r)
		return;

	skb = alloc_skb(STP_RAW_HDR_SIZE + 1, GFP_ATOMIC);
	if (!skb)
		return;

	p = skb_put(skb, STP_RAW_HDR_SIZE + 1);
	p[0] = 0xff;
	p[1] = 1;
	p[2] = 0;
	p[3] = (u8)ev;
	skb_queue_tail(&r->rxq, skb);
	wake_up_interruptible(&r->wq);
}

static const struct stp_client_ops stp_raw_client_ops = {
	.rx	= stp_raw_rx,
	.event	= stp_raw_event,
};

static int stp_raw_probe(struct stp_client *cl)
{
	struct stp_raw *r;
	int minor, ret;

	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	r->cl = cl;
	cl->priv = r;
	cl->client_ops = &stp_raw_client_ops;
	skb_queue_head_init(&r->rxq);
	init_waitqueue_head(&r->wq);

	cdev_init(&r->cdev, &stp_raw_fops);
	r->cdev.owner = THIS_MODULE;
	minor = atomic_inc_return(&stp_raw_minor) - 1;

	ret = cdev_add(&r->cdev, MKDEV(MAJOR(stp_raw_devt), minor), 1);
	if (ret) {
		dev_err(&cl->dev, "cdev_add failed: %d\n", ret);
		goto err_free;
	}

	r->dev = device_create(stp_raw_class, &cl->dev,
			       MKDEV(MAJOR(stp_raw_devt), minor), r,
			       "stp%d", minor);
	if (IS_ERR(r->dev)) {
		ret = PTR_ERR(r->dev);
		dev_err(&cl->dev, "device_create failed: %d\n", ret);
		cdev_del(&r->cdev);
		goto err_free;
	}

	dev_info(&cl->dev, "raw STP client on channel %u -> /dev/stp%d\n",
		 cl->chan, minor);
	return 0;

err_free:
	cl->priv = NULL;
	cl->client_ops = NULL;
	kfree(r);
	return ret;
}

static void stp_raw_remove(struct stp_client *cl)
{
	struct stp_raw *r = cl->priv;

	if (!r)
		return;

	cl->client_ops = NULL;
	cl->priv = NULL;
	device_destroy(stp_raw_class, r->dev->devt);
	cdev_del(&r->cdev);
	skb_queue_purge(&r->rxq);
	kfree(r);
}

static const struct of_device_id stp_raw_match[] = {
	{ .compatible = "stp-client,raw" },
	{ },
};

static struct stp_driver stp_raw_driver = {
	.probe		= stp_raw_probe,
	.remove		= stp_raw_remove,
	.of_match_table	= stp_raw_match,
	.driver		= {
		.name		= "stp-raw",
	},
};

static int __init stp_raw_init(void)
{
	int ret;

	ret = alloc_chrdev_region(&stp_raw_devt, 0, 64, "stp");
	if (ret)
		return ret;

	stp_raw_class = class_create("stp");
	if (IS_ERR(stp_raw_class)) {
		ret = PTR_ERR(stp_raw_class);
		unregister_chrdev_region(stp_raw_devt, 64);
		return ret;
	}

	ret = stp_driver_register(&stp_raw_driver);
	if (ret) {
		class_destroy(stp_raw_class);
		unregister_chrdev_region(stp_raw_devt, 64);
		return ret;
	}
	return 0;
}
module_init(stp_raw_init);

static void __exit stp_raw_exit(void)
{
	stp_driver_unregister(&stp_raw_driver);
	class_destroy(stp_raw_class);
	unregister_chrdev_region(stp_raw_devt, 64);
}
module_exit(stp_raw_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Raw STP character client");
