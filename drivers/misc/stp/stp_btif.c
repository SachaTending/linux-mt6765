// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 BTIF transport and full-mode STP host.
 *
 * [CODE] Register recipe ported from vendor
 *   drivers/misc/mediatek/btif/common/{btif_plat.c,btif_dma_plat.c} in
 *   99-blossom @ 25553381 (see out/ notes).  The stock MT6765 DTB binds
 *   this driver with three reg/IRQ resources: BTIF, TX APDMA, RX APDMA.
 *
 * [CODE] On-wire framing is the vendor "STP full mode" format used by
 *   stp_core.c: 4-byte header (0x80 | seq<<3 | ack, type<<4 | len_hi,
 *   len_lo, header checksum), payload, CRC-16/CCITT little endian.
 *   Before the WMT HIF switch the chip talks "mandatory mode": same header
 *   with a zero checksum and two zero trailer bytes.  Both are parsed.
 *
 * The host exposes payload-only frames to the STP bus; framing lives here.
 */
#include <linux/clk.h>
#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/stp.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include "stp_wmt.h"

/* consys-init owns CONSYS reset + ROM patch; WMT only answers once that is
 * finished.  The BTIF platform device probes earlier, so wait for it. */
extern bool consys_init_ready;

/* ---- BTIF registers (base index 0) ---- */
#define BTIF_RBR		0x00
#define BTIF_IER		0x04
#define BTIF_IIR		0x08
#define BTIF_FIFOCTRL		0x08
#define BTIF_FAKELCR		0x0c
#define BTIF_LSR		0x14
#define BTIF_SLEEP_EN		0x48
#define BTIF_DMA_EN		0x4c
#define BTIF_RTOCNT		0x54
#define BTIF_TRI_LVL		0x60
#define BTIF_WAK		0x64
#define BTIF_WAT_TIME		0x68
#define BTIF_HANDSHAKE		0x6c

#define BTIF_IER_TXEEN		BIT(1)
#define BTIF_IER_RXFEN		BIT(0)
#define BTIF_FIFO_CLR_TX	BIT(2)
#define BTIF_FIFO_CLR_RX	BIT(1)
#define BTIF_DMA_RX		BIT(0)
#define BTIF_DMA_TX		BIT(1)
#define BTIF_DMA_AUTORST	BIT(2)
#define BTIF_TRI_TX(x)		((x) & 0xf)
#define BTIF_TRI_RX(x)		(((x) & 0x7) << 4)
#define BTIF_WAK_BIT		BIT(0)
#define BTIF_HANDSHAKE_EN	BIT(0)

/* ---- APDMA vFIFO registers (base indices 1 = TX, 2 = RX) ---- */
#define DMA_INT_FLAG		0x00
#define DMA_INT_EN		0x04
#define DMA_EN			0x08
#define DMA_RST			0x0c
#define DMA_STOP		0x10
#define DMA_FLUSH		0x14
#define DMA_VFF_ADDR		0x1c
#define DMA_VFF_LEN		0x24
#define DMA_VFF_THRE		0x28
#define DMA_VFF_WPT		0x2c
#define DMA_VFF_RPT		0x30
#define DMA_VFF_VALID_SIZE	0x3c
#define DMA_VFF_LEFT_SIZE	0x40
#define DMA_VFF_ADDR_H		0x54

#define DMA_EN_BIT		BIT(0)
#define DMA_WARM_RST		BIT(0)
#define DMA_HARD_RST		BIT(1)
#define DMA_PTR_MASK		0x0000ffff
#define DMA_PTR_WRAP		0x00010000
#define RX_DMA_INT_THRE		BIT(0)
#define RX_DMA_INT_DONE		BIT(1)
#define TX_DMA_INT_FLAG		BIT(0)

#define BTIF_VFIFO_SIZE		8192
#define STP_HDR_SIZE		4
#define STP_TRAILER_SIZE	2
#define STP_MAX_PAYLOAD		0x0fff

/* WMT opcode 4 (STP configuration) used for the HIF switch. */
#define WMT_OPCODE_STP_CONF	4
#define STP_MODE_BTIF_FULL	0x03
#define WMT_QUERY_STP_CMD	{ 0x01, 0x04, 0x01, 0x00, 0x04 }
#define WMT_SET_STP_CMD		{ 0x01, 0x04, 0x05, 0x00, 0x03, \
				  0xdb, 0x0e, 0x68, 0x01 }

struct btif_dma {
	void __iomem *base;
	dma_addr_t phys;
	void *virt;
	u32 wrap;
};

enum stp_rx_state {
	STP_RX_SYNC,
	STP_RX_TYPE,
	STP_RX_LEN,
	STP_RX_CKSUM,
	STP_RX_DATA,
	STP_RX_CRC1,
	STP_RX_CRC2,
};

struct stp_btif {
	struct stp_host host;
	struct device *dev;

	void __iomem *btif;
	struct clk *clk_btif;
	struct clk *clk_apdma;
	int irq_tx;
	int irq_rx;

	struct btif_dma tx;
	struct btif_dma rx;

	struct mutex tx_lock;
	u8 tx_frame[STP_HDR_SIZE + STP_MAX_PAYLOAD + STP_TRAILER_SIZE];
	u8 txseq;
	u8 txack;
	bool full_mode;
	bool open;
	struct delayed_work rx_poll_work;
	struct delayed_work hif_work;

	enum stp_rx_state rx_state;
	u8 rx_b0;
	u8 rx_b1;
	u8 rx_seq;
	u8 rx_ack;
	bool rx_nak;
	u8 rx_resync;
	u8 rx_chan;
	u16 rx_len;
	u16 rx_count;
	u8 rx_crc_lo;
	u8 rx_buf[STP_MAX_PAYLOAD + 1];

	unsigned long tx_frames;
	unsigned long rx_frames;
	unsigned long rx_bytes;
	unsigned long rx_bad_crc;
	unsigned long rx_bad_cksum;
	unsigned long rx_resyncs;
	unsigned long rx_irqs;
	unsigned long tx_irqs;
	u32 last_rx_int;
	u32 last_tx_int;
	int wmt_query_ret;
	int wmt_set_ret;
};

/*
 * [RE] Vendor mtk_wcn_soc_sw_init() only calls _wmt_soc_mode_ctrl() at a
 * specific point of the patch-download/reset sequence; on MT6765
 * (pda_dl_patch_flag=1) that is *after* patch download and WMT reset.
 * Sending WMT QUERY_STP/SET_STP early (during BTIF open) gets no answer
 * on hardware, and mand mode is sufficient for Wi-Fi and BT HCI.  Keep
 * the switch opt-in instead of blocking boot on two 3 s timeouts.
 */
static bool hif_switch;
module_param(hif_switch, bool, 0644);
MODULE_PARM_DESC(hif_switch,
		 "Send WMT query/set to put CONSYS into STP BTIF full mode (default off)");

static bool assume_full;
module_param(assume_full, bool, 0644);
MODULE_PARM_DESC(assume_full,
		 "Force full-mode parsing even if WMT set was not acknowledged");

static void btif_set(struct device *dev, void __iomem *base, u32 off, u32 bits)
{
	u32 val = readl(base + off);

	writel(val | bits, base + off);
}

static void btif_clear(struct device *dev, void __iomem *base, u32 off, u32 bits)
{
	u32 val = readl(base + off);

	writel(val & ~bits, base + off);
}

static void stp_btif_hw_init(struct stp_btif *b)
{
	void __iomem *base = b->btif;

	/* Vendor hal_btif_hw_init(): normal mode, handshake on, flush both
	 * FIFOs, trigger levels, no loopback, DMA off + auto-reset on.
	 */
	writel(0, base + BTIF_FAKELCR);
	btif_set(b->dev, base, BTIF_HANDSHAKE, BTIF_HANDSHAKE_EN);

	btif_set(b->dev, base, BTIF_FIFOCTRL, BTIF_FIFO_CLR_RX);
	btif_clear(b->dev, base, BTIF_FIFOCTRL, BTIF_FIFO_CLR_RX);
	btif_set(b->dev, base, BTIF_FIFOCTRL, BTIF_FIFO_CLR_TX);
	btif_clear(b->dev, base, BTIF_FIFOCTRL, BTIF_FIFO_CLR_TX);

	writel(BTIF_TRI_TX(8) | BTIF_TRI_RX(1), base + BTIF_TRI_LVL);
	btif_clear(b->dev, base, BTIF_TRI_LVL, BIT(7));

	btif_clear(b->dev, base, BTIF_DMA_EN, BTIF_DMA_RX | BTIF_DMA_TX);
	btif_set(b->dev, base, BTIF_DMA_EN, BTIF_DMA_AUTORST);

	btif_clear(b->dev, base, BTIF_IER, BTIF_IER_TXEEN);
	btif_set(b->dev, base, BTIF_IER, BTIF_IER_RXFEN);
}

static void stp_btif_dma_reset(struct stp_btif *b, struct btif_dma *dma)
{
	int i;

	btif_set(b->dev, dma->base, DMA_RST, DMA_WARM_RST);
	for (i = 0; i < 10; i++) {
		if (!(readl(dma->base + DMA_EN) & DMA_EN_BIT))
			break;
		udelay(100);
	}
	if (i == 10) {
		btif_set(b->dev, dma->base, DMA_RST, DMA_HARD_RST);
		btif_clear(b->dev, dma->base, DMA_RST, DMA_HARD_RST);
		dev_warn(b->dev, "BTIF DMA hard reset (base index %d)\n",
			 dma == &b->tx ? 1 : 2);
	}
}

static void stp_btif_dma_init(struct stp_btif *b, struct btif_dma *dma,
			      u32 threshold, bool is_rx)
{
	stp_btif_dma_reset(b, dma);

	writel(lower_32_bits(dma->phys), dma->base + DMA_VFF_ADDR);
	writel(upper_32_bits(dma->phys), dma->base + DMA_VFF_ADDR_H);
	writel(BTIF_VFIFO_SIZE, dma->base + DMA_VFF_LEN);
	writel(0, dma->base + DMA_VFF_WPT);
	writel(0, dma->base + DMA_VFF_RPT);
	writel(threshold, dma->base + DMA_VFF_THRE);
	dma->wrap = 0;

	if (is_rx) {
		/* Vendor RX flags are W1C. */
		writel(RX_DMA_INT_DONE | RX_DMA_INT_THRE,
		       dma->base + DMA_INT_FLAG);
		writel(RX_DMA_INT_DONE | RX_DMA_INT_THRE,
		       dma->base + DMA_INT_EN);
	} else {
		writel(0, dma->base + DMA_INT_FLAG);
		writel(0, dma->base + DMA_INT_EN);
	}
}

/* Pull AP_WAKEUP_CONSYS low for >1/32 kHz, then release.  Must be called
 * with the BTIF clock enabled; udelay() keeps this safe from any context. */
static void stp_btif_wak(struct stp_btif *b)
{
	btif_clear(b->dev, b->btif, BTIF_WAK, BTIF_WAK_BIT);
	udelay(150);
	btif_set(b->dev, b->btif, BTIF_WAK, BTIF_WAK_BIT);
}

static int stp_btif_dma_send(struct stp_btif *b, const u8 *buf, size_t len)
{
	u32 avail, wpt, tail, wrap;

	if (!b->open)
		return -ENODEV;

	avail = readl(b->tx.base + DMA_VFF_LEFT_SIZE);
	if (len > avail)
		return -ENOSPC;

	wpt = readl(b->tx.base + DMA_VFF_WPT) & DMA_PTR_MASK;
	wrap = readl(b->tx.base + DMA_VFF_WPT) & DMA_PTR_WRAP;
	if (wpt >= BTIF_VFIFO_SIZE)
		wpt = 0;

	tail = min_t(size_t, len, BTIF_VFIFO_SIZE - wpt);
	memcpy(b->tx.virt + wpt, buf, tail);
	if (len > tail)
		memcpy(b->tx.virt, buf + tail, len - tail);
	mb();

	wpt += len;
	if (wpt >= BTIF_VFIFO_SIZE) {
		wpt -= BTIF_VFIFO_SIZE;
		wrap ^= DMA_PTR_WRAP;
	}
	b->tx.wrap = wrap;

	/* Doorbell: enable engine, then publish the new write pointer. */
	writel(DMA_EN_BIT, b->tx.base + DMA_EN);
	writel(wpt | wrap, b->tx.base + DMA_VFF_WPT);
	stp_btif_wak(b);
	return len;
}

static int stp_btif_xmit(struct stp_host *host, u8 chan,
			 const void *buf, size_t len)
{
	struct stp_btif *b = host->priv;
	u8 *frame = b->tx_frame;
	u16 crc;
	int ret;

	if (!b || !buf || len > STP_MAX_PAYLOAD)
		return -EMSGSIZE;

	mutex_lock(&b->tx_lock);

	frame[0] = 0x80;
	frame[1] = ((chan & 0x7) << 4) | ((len >> 8) & 0xf);
	frame[2] = len & 0xff;
	if (b->full_mode) {
		/* Vendor full mode: seq/ack in byte0, header checksum in byte3. */
		frame[0] |= ((b->txseq & 7) << 3) | (b->txack & 7);
		frame[3] = (frame[0] + frame[1] + frame[2]) & 0xff;
		crc = crc_ccitt(0, buf, len);
		frame[STP_HDR_SIZE + len] = crc & 0xff;
		frame[STP_HDR_SIZE + len + 1] = crc >> 8;
	} else {
		/* Mandatory mode: no seq/ack/checksum, zero trailer. */
		frame[3] = 0;
		frame[STP_HDR_SIZE + len] = 0;
		frame[STP_HDR_SIZE + len + 1] = 0;
	}
	memcpy(frame + STP_HDR_SIZE, buf, len);

	ret = stp_btif_dma_send(b, frame, len + STP_HDR_SIZE + STP_TRAILER_SIZE);
	if (ret > 0) {
		b->tx_frames++;
		dev_info_ratelimited(b->dev,
			"STP TX frame chan=%u len=%zu seq=%u ack=%u mode=%s\n",
			chan, len, b->txseq, b->txack,
			b->full_mode ? "full" : "mand");
		if (b->full_mode)
			b->txseq = (b->txseq + 1) & 7;
		ret = len;
	}

	mutex_unlock(&b->tx_lock);
	return ret;
}

static void stp_btif_rx_reset(struct stp_btif *b)
{
	b->rx_state = STP_RX_SYNC;
	b->rx_resync = 0;
}

static void stp_btif_rx_byte(struct stp_btif *b, u8 c)
{
	u8 cksum;

	switch (b->rx_state) {
	case STP_RX_SYNC:
		if (c == 0x55)		/* optional delimiter */
			return;
		if (c == 0x7f) {
			b->rx_resync++;
			if (b->rx_resync >= 4) {
				b->rx_resyncs++;
				b->rx_resync = 0;
				dev_info_ratelimited(b->dev, "STP RX resync\n");
			}
			return;
		}
		b->rx_resync = 0;
		/* Vendor full mode: 0x80 | seq<<3 | ack; mand mode may also use 0x80. */
		if ((c & 0xc0) == 0x80) {
			b->rx_b0 = c;
			b->rx_seq = (c >> 3) & 7;
			b->rx_ack = c & 7;
			b->rx_state = STP_RX_TYPE;
		}
		return;
	case STP_RX_TYPE:
		b->rx_b1 = c;
		b->rx_nak = !!(c & 0x80);
		b->rx_chan = (c & 0x70) >> 4;
		b->rx_len = (c & 0x0f) << 8;
		b->rx_state = STP_RX_LEN;
		return;
	case STP_RX_LEN:
		b->rx_len |= c;
		b->rx_state = STP_RX_CKSUM;
		return;
	case STP_RX_CKSUM:
		cksum = (b->rx_b0 + b->rx_b1 + (u8)b->rx_len) & 0xff;
		if (b->full_mode && cksum != c) {
			b->rx_bad_cksum++;
			dev_warn_ratelimited(b->dev,
				"STP RX bad cksum got=%02x calc=%02x b0=%02x b1=%02x len=%u\n",
				c, cksum, b->rx_b0, b->rx_b1, b->rx_len);
			stp_btif_rx_reset(b);
			return;
		}
		if (b->rx_len == 0) {
			/* Header-only ACK/NAK packet. */
			if (b->full_mode)
				b->txack = b->rx_seq;
			dev_dbg_ratelimited(b->dev,
				"STP RX ACK chan=%u seq=%u ack=%u nak=%d\n",
				b->rx_chan, b->rx_seq, b->rx_ack, b->rx_nak);
			stp_btif_rx_reset(b);
			return;
		}
		if (b->rx_len > STP_MAX_PAYLOAD) {
			dev_warn_ratelimited(b->dev,
				"STP RX bad len=%u chan=%u\n",
				b->rx_len, b->rx_chan);
			stp_btif_rx_reset(b);
			return;
		}
		b->rx_count = 0;
		b->rx_state = STP_RX_DATA;
		return;
	case STP_RX_DATA:
		b->rx_buf[b->rx_count++] = c;
		if (b->rx_count == b->rx_len)
			b->rx_state = STP_RX_CRC1;
		return;
	case STP_RX_CRC1:
		b->rx_crc_lo = c;
		b->rx_state = STP_RX_CRC2;
		return;
	case STP_RX_CRC2:
		if (b->full_mode) {
			u16 calc = crc_ccitt(0, b->rx_buf, b->rx_len);
			u16 got = b->rx_crc_lo | ((u16)c << 8);

			if (calc != got) {
				b->rx_bad_crc++;
				dev_warn_ratelimited(b->dev,
					"STP RX CRC fail len=%u got=%04x calc=%04x seq=%u ack=%u\n",
					b->rx_len, got, calc, b->rx_seq, b->rx_ack);
				stp_btif_rx_reset(b);
				return;
			}
			b->txack = b->rx_seq;
		}
		b->rx_frames++;
		b->rx_bytes += b->rx_len;
		dev_info_ratelimited(b->dev,
			"STP RX frame chan=%u len=%u seq=%u ack=%u head=%*ph\n",
			b->rx_chan, b->rx_len, b->rx_seq, b->rx_ack,
			(int)min_t(u16, b->rx_len, 8), b->rx_buf);
		stp_host_rx(&b->host, b->rx_chan, b->rx_buf, b->rx_len);
		stp_btif_rx_reset(b);
		return;
	}
}

static void stp_btif_rx_drain(struct stp_btif *b)
{
	int pass;

	for (pass = 0; pass < 16; pass++) {
		u32 valid = readl(b->rx.base + DMA_VFF_VALID_SIZE);
		u32 rpt, tail, chunk, i;

		if (!valid)
			break;

		rpt = readl(b->rx.base + DMA_VFF_RPT) & DMA_PTR_MASK;
		if (rpt >= BTIF_VFIFO_SIZE)
			rpt = 0;
		tail = BTIF_VFIFO_SIZE - rpt;
		chunk = min_t(u32, valid, tail);

		for (i = 0; i < chunk; i++)
			stp_btif_rx_byte(b, ((u8 *)b->rx.virt)[rpt + i]);

		rpt += chunk;
		if (rpt >= BTIF_VFIFO_SIZE) {
			rpt -= BTIF_VFIFO_SIZE;
			b->rx.wrap ^= DMA_PTR_WRAP;
		}
		writel(rpt | b->rx.wrap, b->rx.base + DMA_VFF_RPT);
	}
}

static irqreturn_t stp_btif_rx_irq(int irq, void *dev_id)
{
	struct stp_btif *b = dev_id;
	u32 flag;

	if (!READ_ONCE(b->open))
		return IRQ_NONE;

	flag = readl(b->rx.base + DMA_INT_FLAG);
	b->last_rx_int = flag;
	b->rx_irqs++;
	/* W1C: DONE | THRE. */
	writel(RX_DMA_INT_DONE | RX_DMA_INT_THRE,
	       b->rx.base + DMA_INT_FLAG);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t stp_btif_rx_thread(int irq, void *dev_id)
{
	struct stp_btif *b = dev_id;

	if (READ_ONCE(b->open))
		stp_btif_rx_drain(b);
	return IRQ_HANDLED;
}

static irqreturn_t stp_btif_tx_irq(int irq, void *dev_id)
{
	struct stp_btif *b = dev_id;
	u32 flag;

	if (!READ_ONCE(b->open))
		return IRQ_NONE;

	flag = readl(b->tx.base + DMA_INT_FLAG);
	b->last_tx_int = flag;
	b->tx_irqs++;
	/* TX vFIFO drained: clear flag, keep TX IER off until the next send. */
	writel(flag, b->tx.base + DMA_INT_FLAG);
	return IRQ_HANDLED;
}

static int stp_btif_set_full_mode(struct stp_btif *b)
{
	static const u8 query[] = WMT_QUERY_STP_CMD;
	static const u8 set[] = WMT_SET_STP_CMD;
	u8 resp[32];
	size_t rlen;
	int ret;

	if (!hif_switch) {
		dev_info(b->dev, "STP BTIF: hif_switch=0, staying in mand mode\n");
		b->full_mode = assume_full;
		return 0;
	}

	rlen = sizeof(resp);
	ret = stp_wmt_cmd(&b->host, query, sizeof(query),
			  WMT_OPCODE_STP_CONF, resp, &rlen, 3000);
	b->wmt_query_ret = ret;
	if (ret)
		dev_warn(b->dev, "WMT query STP options failed: %d (continuing to set)\n", ret);
	else
		dev_info(b->dev, "STP BTIF: query = %*ph\n", (int)rlen, resp);

	/*
	 * [USER log] FW never answers HIF query in this state, but the vendor
	 * set command may still switch the link.  Try it even when query timed
	 * out, instead of leaving the host in mandatory mode forever.
	 */
	rlen = sizeof(resp);
	ret = stp_wmt_cmd(&b->host, set, sizeof(set),
			  WMT_OPCODE_STP_CONF, resp, &rlen, 3000);
	b->wmt_set_ret = ret;
	if (ret)
		dev_warn(b->dev, "WMT set STP_BTIF_FULL failed: %d (staying in mand mode)\n", ret);
	else
		dev_info(b->dev, "STP BTIF: set = %*ph\n", (int)rlen, resp);

	/* [UNVERIFIED] Default: only trust full mode if FW acknowledged set.
	 * stp_btif.assume_full=1 forces full-mode parsing for experiments. */
	b->full_mode = (ret == 0) || assume_full;
	msleep(10);
	return 0;
}

static void stp_btif_hif_work(struct work_struct *work)
{
	struct stp_btif *b = container_of(to_delayed_work(work),
					  struct stp_btif, hif_work);
	int ret;

	if (!READ_ONCE(b->open))
		return;

	ret = stp_btif_set_full_mode(b);
	if (ret)
		dev_warn(b->dev, "continuing with full_mode=%d\n", b->full_mode);
}

static void stp_btif_rx_poll(struct work_struct *work)
{
	struct stp_btif *b = container_of(to_delayed_work(work),
					  struct stp_btif, rx_poll_work);

	if (!READ_ONCE(b->open))
		return;

	/*
	 * Safety net for missed edge-triggered RX DMA IRQs / sleeping firmware:
	 * pulse WAK and nudge TX doorbell so CONSYS can DMA pending responses
	 * into the host vFIFO, then drain anything that arrived.
	 */
	stp_btif_wak(b);
	{
		u32 wpt = readl(b->tx.base + DMA_VFF_WPT);

		writel(DMA_EN_BIT, b->tx.base + DMA_EN);
		writel(wpt, b->tx.base + DMA_VFF_WPT);
	}
	if (readl(b->rx.base + DMA_VFF_VALID_SIZE) ||
	    (readl(b->rx.base + DMA_INT_FLAG) & (RX_DMA_INT_DONE | RX_DMA_INT_THRE))) {
		writel(RX_DMA_INT_DONE | RX_DMA_INT_THRE,
		       b->rx.base + DMA_INT_FLAG);
		stp_btif_rx_drain(b);
	}

	schedule_delayed_work(&b->rx_poll_work, msecs_to_jiffies(10));
}

static int stp_btif_open(struct stp_host *host)
{
	struct stp_btif *b = host->priv;

	if (b->open)
		return 0;

	/* [CODE] consys-init sets this after the ROM patch is downloaded;
	 * without it CONSYS does not answer WMT commands on BTIF.  Defer hub
	 * binding until consys-init is ready instead of blocking boot or
	 * opening a half-ready transport. */
	if (!consys_init_ready)
		return -EPROBE_DEFER;

	if (b->clk_btif)
		clk_prepare_enable(b->clk_btif);
	if (b->clk_apdma)
		clk_prepare_enable(b->clk_apdma);

	stp_btif_hw_init(b);
	stp_btif_dma_init(b, &b->tx, BTIF_VFIFO_SIZE - 7, false);
	stp_btif_dma_init(b, &b->rx, 1, true);

	writel(DMA_EN_BIT, b->tx.base + DMA_EN);
	writel(DMA_EN_BIT, b->rx.base + DMA_EN);
	btif_set(b->dev, b->btif, BTIF_DMA_EN, BTIF_DMA_TX | BTIF_DMA_RX);

	/* Let the RX thread process WMT events while we switch modes. */
	b->open = true;
	stp_btif_wak(b);

	/* Edge-triggered IRQs can miss an already-pending RX flag; drain once
	 * after enabling so a pending WMT response is not stranded. */
	if (readl(b->rx.base + DMA_INT_FLAG) & (RX_DMA_INT_DONE | RX_DMA_INT_THRE)) {
		writel(RX_DMA_INT_DONE | RX_DMA_INT_THRE,
		       b->rx.base + DMA_INT_FLAG);
		stp_btif_rx_drain(b);
	}

	schedule_delayed_work(&b->rx_poll_work, msecs_to_jiffies(10));

	/*
	 * Run HIF switch async: WMT commands can take ~1s to get a response
	 * (FW wake/poll). Blocking open/probe hangs boot for the timeout.
	 */
	schedule_delayed_work(&b->hif_work, msecs_to_jiffies(100));

	dev_info(b->dev, "STP BTIF host open (full_mode=%d, hif async)\n",
		 b->full_mode);
	return 0;
}

static void stp_btif_close(struct stp_host *host)
{
	struct stp_btif *b = host->priv;

	if (!b->open)
		return;

	b->open = false;
	cancel_delayed_work_sync(&b->hif_work);
	cancel_delayed_work_sync(&b->rx_poll_work);
	btif_clear(b->dev, b->btif, BTIF_DMA_EN, BTIF_DMA_TX | BTIF_DMA_RX);
	writel(0, b->tx.base + DMA_EN);
	writel(0, b->rx.base + DMA_EN);

	if (b->clk_apdma)
		clk_disable_unprepare(b->clk_apdma);
	if (b->clk_btif)
		clk_disable_unprepare(b->clk_btif);
}

static void stp_btif_poll(struct stp_host *host)
{
	struct stp_btif *b = host->priv;
	static const u8 ack6[6] = { 0x80, 0x00, 0x00, 0x00, 0x00, 0x00 };

	if (!READ_ONCE(b->open))
		return;

	stp_btif_wak(b);
	/* Sparse real STP TX nudge (caller paces this ~1s). */
	if (mutex_trylock(&b->tx_lock)) {
		stp_btif_dma_send(b, ack6, sizeof(ack6));
		mutex_unlock(&b->tx_lock);
	}
	if (readl(b->rx.base + DMA_VFF_VALID_SIZE) ||
	    (readl(b->rx.base + DMA_INT_FLAG) & (RX_DMA_INT_DONE | RX_DMA_INT_THRE))) {
		writel(RX_DMA_INT_DONE | RX_DMA_INT_THRE,
		       b->rx.base + DMA_INT_FLAG);
		stp_btif_rx_drain(b);
	}
}

static void stp_btif_dump(struct stp_host *host)
{
	struct stp_btif *b = host->priv;

	dev_err(b->dev,
		"STP BTIF dump: open=%d full=%d txseq=%u txack=%u rx_state=%d "
		"tx_frames=%lu rx_frames=%lu rx_bytes=%lu crc_fail=%lu "
		"cksum_fail=%lu resyncs=%lu rx_irqs=%lu tx_irqs=%lu "
		"last_rx_int=0x%x last_tx_int=0x%x "
		"tx_wpt=0x%x rx_wpt=0x%x rx_rpt=0x%x rx_valid=%u "
		"rx_int_flag=0x%x btif_lsr=0x%x\n",
		b->open, b->full_mode, b->txseq, b->txack, b->rx_state,
		b->tx_frames, b->rx_frames, b->rx_bytes, b->rx_bad_crc,
		b->rx_bad_cksum, b->rx_resyncs, b->rx_irqs, b->tx_irqs,
		b->last_rx_int, b->last_tx_int,
		readl(b->tx.base + DMA_VFF_WPT),
		readl(b->rx.base + DMA_VFF_WPT),
		readl(b->rx.base + DMA_VFF_RPT),
		readl(b->rx.base + DMA_VFF_VALID_SIZE),
		readl(b->rx.base + DMA_INT_FLAG),
		readl(b->btif + BTIF_LSR));
}

static const struct stp_host_ops stp_btif_host_ops = {
	.open	= stp_btif_open,
	.close	= stp_btif_close,
	.xmit	= stp_btif_xmit,
	.poll	= stp_btif_poll,
	.dump	= stp_btif_dump,
};

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct stp_btif *b = dev_get_drvdata(dev);
	u32 tx_wpt = 0, tx_rpt = 0, rx_wpt = 0, rx_rpt = 0;
	u32 tx_ier = 0, rx_ier = 0, tx_flag = 0, rx_flag = 0;
	u32 btif_ier = 0, btif_lsr = 0, btif_iir = 0;

	if (READ_ONCE(b->open)) {
		tx_wpt = readl(b->tx.base + DMA_VFF_WPT);
		tx_rpt = readl(b->tx.base + DMA_VFF_RPT);
		rx_wpt = readl(b->rx.base + DMA_VFF_WPT);
		rx_rpt = readl(b->rx.base + DMA_VFF_RPT);
		tx_ier = readl(b->tx.base + DMA_INT_EN);
		rx_ier = readl(b->rx.base + DMA_INT_EN);
		tx_flag = readl(b->tx.base + DMA_INT_FLAG);
		rx_flag = readl(b->rx.base + DMA_INT_FLAG);
		btif_ier = readl(b->btif + BTIF_IER);
		btif_lsr = readl(b->btif + BTIF_LSR);
		btif_iir = readl(b->btif + BTIF_IIR);
	}

	return sysfs_emit(buf,
		"open=%d full=%d txseq=%u txack=%u rx_state=%d\n"
		"frames tx=%lu rx=%lu bytes=%lu crc_fail=%lu cksum_fail=%lu resyncs=%lu\n"
		"irqs rx=%lu tx=%lu last_rx_int=0x%x last_tx_int=0x%x\n"
		"wmt query=%d set=%d\n"
		"tx_dma wpt=0x%x rpt=0x%x ier=0x%x flag=0x%x\n"
		"rx_dma wpt=0x%x rpt=0x%x ier=0x%x flag=0x%x\n"
		"btif ier=0x%x lsr=0x%x iir=0x%x\n",
		b->open, b->full_mode, b->txseq, b->txack, b->rx_state,
		b->tx_frames, b->rx_frames, b->rx_bytes, b->rx_bad_crc,
		b->rx_bad_cksum, b->rx_resyncs,
		b->rx_irqs, b->tx_irqs, b->last_rx_int, b->last_tx_int,
		b->wmt_query_ret, b->wmt_set_ret,
		tx_wpt, tx_rpt, tx_ier, tx_flag,
		rx_wpt, rx_rpt, rx_ier, rx_flag,
		btif_ier, btif_lsr, btif_iir);
}
static DEVICE_ATTR_RO(state);

static int stp_btif_probe(struct platform_device *pdev)
{
	struct stp_btif *b;
	int ret;

	b = devm_kzalloc(&pdev->dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	b->dev = &pdev->dev;
	b->host.dev = &pdev->dev;
	b->host.ops = &stp_btif_host_ops;
	b->host.priv = b;
	platform_set_drvdata(pdev, b);
	mutex_init(&b->tx_lock);
	INIT_DELAYED_WORK(&b->rx_poll_work, stp_btif_rx_poll);
	INIT_DELAYED_WORK(&b->hif_work, stp_btif_hif_work);
	b->wmt_query_ret = -ENODATA;
	b->wmt_set_ret = -ENODATA;

	b->btif = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(b->btif))
		return PTR_ERR(b->btif);
	b->tx.base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(b->tx.base))
		return PTR_ERR(b->tx.base);
	b->rx.base = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(b->rx.base))
		return PTR_ERR(b->rx.base);

	b->irq_tx = platform_get_irq(pdev, 1);
	if (b->irq_tx < 0)
		return b->irq_tx;
	b->irq_rx = platform_get_irq(pdev, 2);
	if (b->irq_rx < 0)
		return b->irq_rx;

	b->clk_btif = devm_clk_get(&pdev->dev, "btifc");
	if (IS_ERR(b->clk_btif)) {
		dev_info(&pdev->dev, "btifc clock unavailable\n");
		b->clk_btif = NULL;
	}
	b->clk_apdma = devm_clk_get(&pdev->dev, "apdmac");
	if (IS_ERR(b->clk_apdma)) {
		dev_info(&pdev->dev, "apdmac clock unavailable\n");
		b->clk_apdma = NULL;
	}

	b->tx.virt = dma_alloc_coherent(&pdev->dev, BTIF_VFIFO_SIZE,
					&b->tx.phys, GFP_KERNEL);
	if (!b->tx.virt)
		return -ENOMEM;
	b->rx.virt = dma_alloc_coherent(&pdev->dev, BTIF_VFIFO_SIZE,
					&b->rx.phys, GFP_KERNEL);
	if (!b->rx.virt) {
		dma_free_coherent(&pdev->dev, BTIF_VFIFO_SIZE,
				  b->tx.virt, b->tx.phys);
		return -ENOMEM;
	}

	ret = devm_request_irq(&pdev->dev, b->irq_tx, stp_btif_tx_irq,
			       0, "btif-tx-dma", b);
	if (ret)
		goto err_dma;
	ret = devm_request_threaded_irq(&pdev->dev, b->irq_rx,
					stp_btif_rx_irq, stp_btif_rx_thread,
					IRQF_ONESHOT, "btif-rx-dma", b);
	if (ret)
		goto err_dma;

	ret = device_create_file(&pdev->dev, &dev_attr_state);
	if (ret)
		goto err_dma;

	ret = stp_host_register(&b->host);
	if (ret)
		goto err_sysfs;

	dev_info(&pdev->dev,
		 "STP BTIF host ready: regs %p/%p/%p irq %d/%d vFIFO %u\n",
		 b->btif, b->tx.base, b->rx.base, b->irq_tx, b->irq_rx,
		 BTIF_VFIFO_SIZE);
	return 0;

err_sysfs:
	device_remove_file(&pdev->dev, &dev_attr_state);
err_dma:
	dma_free_coherent(&pdev->dev, BTIF_VFIFO_SIZE, b->rx.virt, b->rx.phys);
	dma_free_coherent(&pdev->dev, BTIF_VFIFO_SIZE, b->tx.virt, b->tx.phys);
	return ret;
}

static void stp_btif_remove(struct platform_device *pdev)
{
	struct stp_btif *b = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&b->hif_work);
	cancel_delayed_work_sync(&b->rx_poll_work);
	stp_host_unregister(&b->host);
	device_remove_file(&pdev->dev, &dev_attr_state);
	dma_free_coherent(&pdev->dev, BTIF_VFIFO_SIZE, b->rx.virt, b->rx.phys);
	dma_free_coherent(&pdev->dev, BTIF_VFIFO_SIZE, b->tx.virt, b->tx.phys);
}

static const struct of_device_id stp_btif_match[] = {
	{ .compatible = "mediatek,btif" },
	{ },
};
MODULE_DEVICE_TABLE(of, stp_btif_match);

static struct platform_driver stp_btif_driver = {
	.probe		= stp_btif_probe,
	.remove		= stp_btif_remove,
	.driver		= {
		.name		= "stp-btif",
		.of_match_table	= stp_btif_match,
	},
};

module_platform_driver(stp_btif_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6765 BTIF transport and STP full-mode host");
