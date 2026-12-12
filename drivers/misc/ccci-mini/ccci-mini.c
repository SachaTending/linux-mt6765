// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal MediaTek CCCI (ECCCI) driver - milestone M1.
 *
 * Purpose: get modem subsystem 1 (MD1) on MT6765 as far as the AP side is
 * concerned: enable the MD clocks/gates, program the MD source clock, run the
 * vendor PLL bring-up, release the MD boot vector and detect the HS1
 * handshake in the CCIF SRAM.  CLDMA and the /dev/ttyC0 AT channel are later
 * milestones.
 *
 * IMPORTANT: MD1 MTCMOS is *not* powered by this driver.  On this device the
 * bootloader (LK) has already powered it up (and may already be running the
 * modem), so re-running the SCPSYS power-on sequence fights a live subsystem
 * and wedges the interconnect.  The driver therefore only ever touches MD
 * register space after checking the SPM status bit that says MD1 is on.
 *
 * Register sequences are reverse-engineered from the vendor driver
 * drivers/misc/mediatek/eccci/mt6765/md_sys1_platform.c; see
 * out/18-ccci-minimal.md for the full write-up.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

/* AP-view bases of the blocks we touch. */
#define INFRA_AO_BASE		0x10001000
#define TOPCKGEN_BASE		0x10000000
#define APMIXED_BASE		0x1000c000
#define SPM_BASE		0x10006000

/* SPM status of the MD1 domain (mt6765-pm-domains.h). */
#define SPM_PWR_STATUS		0x180
#define SPM_PWR_STATUS_2ND	0x184
#define SPM_MD1_ACK		BIT(0)

/* MD-space register windows (AP can access them only while MD1 is on). */
#define MD_PLLMIXED_BASE	0x20140000
#define MD_CLKSW_BASE		0x20150000
#define MD_GLOBAL_CON0		0x20000450
#define MD_BOOT_VECTOR_EN	0x20000024
#define MD_RGU_BASE		0x200f0100

/* infracfg (AP view) offsets, from cldma_reg.h. */
#define INFRA_AP2MD_DUMMY_REG	0x370
#define INFRA_AP2MD_DUMMY_BIT	0
#define INFRA_PERI2MD_PROT_EN	0x220
#define INFRA_PERI2MD_PROT_RDY	0x228
#define INFRA_PERI2MD_PROT_SET	0x2a0
#define INFRA_PERI2MD_PROT_CLR	0x2a4
#define INFRA_PERI2MD_PROT_BIT	7
#define INFRA_MD2PERI_PROT_EN	0x250
#define INFRA_MD2PERI_PROT_RDY	0x258
#define INFRA_MD2PERI_PROT_SET	0x2a8
#define INFRA_MD2PERI_PROT_CLR	0x2ac
#define INFRA_MD2PERI_PROT_BIT	6
#define INFRA_AO_MD_SRCCLKENA	0xf0c

/* CCIF AP view. */
#define APCCIF_RCHNUM		0x10
#define APCCIF_ACK		0x14
#define APCCIF_CHDATA		0x100
#define CCIF_SRAM_CH		15	/* RINGQ_SRAM */

/* Handshake values written by the modem into the CCIF SRAM. */
#define MD_INIT_CHK_ID		0x5555ffffu
#define MD_INIT_START_BOOT	0x0

#define MD_WDT_MODE_KEY		0x55000030

#define PLL_TIMEOUT_US		5000000
#define POLL_TIMEOUT_US		500000

struct ccci_mini {
	struct device *dev;

	void __iomem *infracfg;
	void __iomem *topckgen;
	void __iomem *apmixed;
	void __iomem *spm;
	void __iomem *cldma;
	void __iomem *cldma_misc;
	void __iomem *ccif_ap;
	void __iomem *ccif_md;

	void __iomem *md_pll;
	void __iomem *md_clksw;
	void __iomem *md_global;
	void __iomem *md_boot_vec;
	void __iomem *md_rgu;

	struct clk *clk_md26m;
	struct clk *clk_md32k;

	bool prepared;
	bool pll_done;
	bool boot_released;
};

static bool autoboot;
module_param(autoboot, bool, 0644);
MODULE_PARM_DESC(autoboot, "Run the AP-side bring-up during probe (default: no)");

static inline void ck_writel(void __iomem *base, u32 off, u32 val)
{
	writel(val, base + off);
}

static inline u32 ck_readl(void __iomem *base, u32 off)
{
	return readl(base + off);
}

/* Is the MD1 MTCMOS domain powered (both SPM status bits set)? */
static bool ck_md1_on(struct ccci_mini *c)
{
	u32 sta = ck_readl(c->spm, SPM_PWR_STATUS);
	u32 sta2 = ck_readl(c->spm, SPM_PWR_STATUS_2ND);

	return (sta & SPM_MD1_ACK) && (sta2 & SPM_MD1_ACK);
}

static int ck_require_md1(struct ccci_mini *c)
{
	if (ck_md1_on(c))
		return 0;

	dev_err(c->dev,
		"MD1 MTCMOS is OFF (SPM sta 0x%08x/0x%08x); refusing to touch MD registers\n",
		ck_readl(c->spm, SPM_PWR_STATUS),
		ck_readl(c->spm, SPM_PWR_STATUS_2ND));
	return -ENODEV;
}

static int ck_poll_set(struct ccci_mini *c, void __iomem *base, u32 off,
		       u32 mask, bool want_set, unsigned long timeout_us)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout_atomic(base + off, val,
					want_set ? ((val & mask) == mask) :
						   ((val & mask) == 0),
					100, timeout_us);
	if (ret)
		dev_err(c->dev, "timeout polling %p+0x%03x mask 0x%x (%s)\n",
			base, off, mask, want_set ? "set" : "clear");
	return ret;
}

static int ck_md_pll_init(struct ccci_mini *c)
{
	u32 val;
	int ret, cnt = 0;

	/* Wait until the MD PLL block reports a non-zero version. */
	ret = readl_poll_timeout_atomic(c->md_pll, val, val != 0, 1000,
					PLL_TIMEOUT_US);
	if (ret) {
		dev_err(c->dev, "MD PLL block not responding (0x%08x)\n", val);
		return ret;
	}
	dev_info(c->dev, "MD PLL version: 0x%08x\n", val);

	/* 26M clock square-wave low-pass filter. */
	val = readl(c->apmixed);
	writel(val | 0x2, c->apmixed);
	udelay(100);

	/* Default md_srclkena_ack settle time = 136T 32K. */
	ck_writel(c->md_pll, 0x4, 0x02020e88);

	/* PLL init. */
	ck_writel(c->md_pll, 0x60, 0x801713b1);
	ck_writel(c->md_pll, 0x58, 0x80171400);
	ck_writel(c->md_pll, 0x50, 0x80229e00);
	ck_writel(c->md_pll, 0x48, 0x80204e00);
	ck_writel(c->md_pll, 0x40, 0x80213c00);

	ret = ck_poll_set(c, c->md_pll, 0xc00, BIT(14), false, PLL_TIMEOUT_US);
	if (ret)
		return ret;

	val = ck_readl(c->md_pll, 0x64);
	ck_writel(c->md_pll, 0x64, val & ~BIT(7));

	ck_writel(c->md_pll, 0x104, 0x04c43100);

	/* Kick the PLL and wait for it to latch; re-write every 100 ms. */
	for (;;) {
		ck_writel(c->md_pll, 0x10, 0x00100010);
		usleep_range(20000, 25000);
		val = ck_readl(c->md_pll, 0x10);
		if (val == 0x00100010)
			break;
		if (++cnt % 5 == 0)
			dev_info(c->dev, "PLL still locking (0x%08x, %d)\n",
				 val, cnt);
		if ((u64)cnt * 20000 > PLL_TIMEOUT_US) {
			dev_err(c->dev, "PLL lock timeout (0x%08x)\n", val);
			return -ETIMEDOUT;
		}
	}
	dev_info(c->dev, "PLL locked after %d tries\n", cnt + 1);

	ret = ck_poll_set(c, c->md_clksw, 0x84, BIT(15), true, PLL_TIMEOUT_US);
	if (ret)
		return ret;

	val = ck_readl(c->md_clksw, 0x24);
	ck_writel(c->md_clksw, 0x24, val | 0x3);
	val = ck_readl(c->md_clksw, 0x24);
	ck_writel(c->md_clksw, 0x24, val | 0x58103fc);
	val = ck_readl(c->md_clksw, 0x28);
	ck_writel(c->md_clksw, 0x28, val | 0x10);

	ck_writel(c->md_clksw, 0x20, 0x1);
	ck_writel(c->md_pll, 0x314, 0xffff);
	ck_writel(c->md_pll, 0x318, 0xffff);

	/* "MD PLL has been initialised" marker. */
	ck_writel(c->md_pll, 0xf00, 0x62930000);

	return 0;
}

static void ck_pre_access(struct ccci_mini *c)
{
	u32 val;

	/* Clear the AP2MD dummy flag so MD registers become accessible. */
	val = ck_readl(c->infracfg, INFRA_AP2MD_DUMMY_REG);
	ck_writel(c->infracfg, INFRA_AP2MD_DUMMY_REG,
		  val & ~BIT(INFRA_AP2MD_DUMMY_BIT));

	/* Block MD -> peri while we program it. */
	ck_writel(c->infracfg, INFRA_MD2PERI_PROT_SET,
		  BIT(INFRA_MD2PERI_PROT_BIT));
	ck_poll_set(c, c->infracfg, INFRA_MD2PERI_PROT_RDY,
		    BIT(INFRA_MD2PERI_PROT_BIT), true, POLL_TIMEOUT_US);
}

static void ck_post_access(struct ccci_mini *c)
{
	/* Block AP -> MD once the boot vector has been released. */
	ck_writel(c->infracfg, INFRA_PERI2MD_PROT_SET,
		  BIT(INFRA_PERI2MD_PROT_BIT));
	ck_poll_set(c, c->infracfg, INFRA_PERI2MD_PROT_RDY,
		    BIT(INFRA_PERI2MD_PROT_BIT), true, POLL_TIMEOUT_US);

	/* Allow MD -> peri again. */
	ck_writel(c->infracfg, INFRA_MD2PERI_PROT_CLR,
		  BIT(INFRA_MD2PERI_PROT_BIT));
	ck_poll_set(c, c->infracfg, INFRA_MD2PERI_PROT_RDY,
		    BIT(INFRA_MD2PERI_PROT_BIT), false, POLL_TIMEOUT_US);

	/* Set the AP2MD dummy flag and let MD access AP. */
	ck_writel(c->infracfg, INFRA_AP2MD_DUMMY_REG,
		  ck_readl(c->infracfg, INFRA_AP2MD_DUMMY_REG) |
		  BIT(INFRA_AP2MD_DUMMY_BIT));
}

static int ck_ap_prepare(struct ccci_mini *c)
{
	u32 val;
	int ret;

	if (c->prepared)
		return 0;

	/*
	 * Modem clock setting.  The md_26m/md_32k gates are
	 * "clear-to-enable"; do it both through the clock framework and with
	 * a raw write, mirroring the vendor code.
	 */
	ret = clk_prepare_enable(c->clk_md26m);
	if (ret) {
		dev_err(c->dev, "cannot enable md_26m: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(c->clk_md32k);
	if (ret) {
		dev_err(c->dev, "cannot enable md_32k: %d\n", ret);
		clk_disable_unprepare(c->clk_md26m);
		return ret;
	}
	val = readl(c->topckgen);
	writel(val & ~(BIT(8) | BIT(9)), c->topckgen);

	/* MD source clock enable (low byte = 0x21). */
	val = ck_readl(c->infracfg, INFRA_AO_MD_SRCCLKENA);
	val = (val & ~0xff) | 0x21;
	ck_writel(c->infracfg, INFRA_AO_MD_SRCCLKENA, val);

	ck_pre_access(c);
	c->prepared = true;
	dev_info(c->dev, "AP side prepared (md clocks + srcclkena)\n");
	return 0;
}

static int ck_let_md_go(struct ccci_mini *c)
{
	int ret;

	ret = ck_require_md1(c);
	if (ret)
		return ret;
	if (c->boot_released)
		return 0;

	/* Make the boot vector take effect. */
	ck_writel(c->md_boot_vec, 0, 1);
	dev_info(c->dev, "boot vector released (reads 0x%08x)\n",
		 ck_readl(c->md_boot_vec, 0));

	ck_post_access(c);
	c->boot_released = true;
	return 0;
}

/*
 * Poll the CCIF SRAM for the HS1 control packet: the modem writes
 * MD_INIT_START_BOOT into data[1] and MD_INIT_CHK_ID into reserved.
 */
static int ck_wait_hs1(struct ccci_mini *c, unsigned long timeout_ms,
		       u32 *out_data1, u32 *out_reserved)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	u32 data0, data1, reserved;

	for (;;) {
		u32 chnum = ck_readl(c->ccif_ap, APCCIF_RCHNUM);

		if (chnum & BIT(CCIF_SRAM_CH)) {
			ck_writel(c->ccif_ap, APCCIF_ACK, chnum & 0xffff);
			dev_info(c->dev, "CCIF SRAM channel asserted\n");
		}

		data0 = ck_readl(c->ccif_ap, APCCIF_CHDATA + 0x0);
		data1 = ck_readl(c->ccif_ap, APCCIF_CHDATA + 0x4);
		reserved = ck_readl(c->ccif_ap, APCCIF_CHDATA + 0xc);

		if (out_data1)
			*out_data1 = data1;
		if (out_reserved)
			*out_reserved = reserved;

		if (data1 == MD_INIT_START_BOOT &&
		    reserved == MD_INIT_CHK_ID) {
			dev_info(c->dev,
				 "HS1 handshake seen: data0=0x%08x data1=0x%08x reserved=0x%08x\n",
				 data0, data1, reserved);
			return 0;
		}

		if (time_after(jiffies, deadline)) {
			dev_warn(c->dev,
				 "no HS1 after %lu ms: data0=0x%08x data1=0x%08x reserved=0x%08x\n",
				 timeout_ms, data0, data1, reserved);
			return -ETIMEDOUT;
		}
		msleep(20);
	}
}

/* ---------------------------- sysfs ---------------------------- */

static ssize_t boot_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ccci_mini *c = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	if (!enable)
		return count;

	ret = ck_ap_prepare(c);
	if (ret)
		return ret;

	if (!ck_md1_on(c)) {
		dev_warn(c->dev,
			 "MD1 is off: AP side prepared only; not touching MD registers. "
			 "Power the modem on from the bootloader or set md1_on=1 to force.\n");
		return count;
	}

	ret = ck_md_pll_init(c);
	if (ret)
		return ret;
	c->pll_done = true;

	ret = ck_let_md_go(c);
	if (ret)
		return ret;

	ck_wait_hs1(c, 3000, NULL, NULL);
	return count;
}
static DEVICE_ATTR_WO(boot);

static ssize_t pll_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct ccci_mini *c = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	if (!enable)
		return count;

	ret = ck_ap_prepare(c);
	if (ret)
		return ret;
	ret = ck_require_md1(c);
	if (ret)
		return ret;
	if (c->boot_released) {
		dev_err(c->dev, "boot vector already released, refusing PLL re-init\n");
		return -EBUSY;
	}

	ret = ck_md_pll_init(c);
	if (ret)
		return ret;
	c->pll_done = true;
	return count;
}
static DEVICE_ATTR_WO(pll);

static ssize_t go_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	struct ccci_mini *c = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;
	if (!enable)
		return count;
	if (!c->pll_done) {
		dev_err(c->dev, "PLL not initialised yet (write 1 to pll first)\n");
		return -EPERM;
	}

	ret = ck_let_md_go(c);
	if (ret)
		return ret;
	ck_wait_hs1(c, 3000, NULL, NULL);
	return count;
}
static DEVICE_ATTR_WO(go);

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ccci_mini *c = dev_get_drvdata(dev);
	u32 data0, data1, hdr, reserved;
	bool md1 = ck_md1_on(c);

	data0 = ck_readl(c->ccif_ap, APCCIF_CHDATA + 0x0);
	data1 = ck_readl(c->ccif_ap, APCCIF_CHDATA + 0x4);
	hdr = ck_readl(c->ccif_ap, APCCIF_CHDATA + 0x8);
	reserved = ck_readl(c->ccif_ap, APCCIF_CHDATA + 0xc);

	return sysfs_emit(buf,
			  "prepared=%d md1_on=%d pll_done=%d boot_released=%d hs1=%d\n"
			  "spm: pwr_status=0x%08x pwr_status_2nd=0x%08x\n"
			  "ccif_rchnum=0x%08x\n"
			  "sram: data0=0x%08x data1=0x%08x hdr=0x%08x reserved=0x%08x\n"
			  "pll_ver=0x%08x pll_marker=0x%08x clksw24=0x%08x clksw84=0x%08x\n"
			  "srclkena=0x%08x ap2md=0x%08x md2peri_en=0x%08x peri2md_en=0x%08x\n",
			  c->prepared, md1, c->pll_done, c->boot_released,
			  (data1 == MD_INIT_START_BOOT &&
			   reserved == MD_INIT_CHK_ID),
			  ck_readl(c->spm, SPM_PWR_STATUS),
			  ck_readl(c->spm, SPM_PWR_STATUS_2ND),
			  ck_readl(c->ccif_ap, APCCIF_RCHNUM),
			  data0, data1, hdr, reserved,
			  md1 ? ck_readl(c->md_pll, 0x0) : 0,
			  md1 ? ck_readl(c->md_pll, 0xf00) : 0,
			  md1 ? ck_readl(c->md_clksw, 0x24) : 0,
			  md1 ? ck_readl(c->md_clksw, 0x84) : 0,
			  ck_readl(c->infracfg, INFRA_AO_MD_SRCCLKENA),
			  ck_readl(c->infracfg, INFRA_AP2MD_DUMMY_REG),
			  ck_readl(c->infracfg, INFRA_MD2PERI_PROT_EN),
			  ck_readl(c->infracfg, INFRA_PERI2MD_PROT_EN));
}
static DEVICE_ATTR_RO(status);

static ssize_t lk_info_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	u32 info[12] = { 0 };
	int ret;

	ret = of_property_read_u32_array(dev->of_node, "ccci,modem_info_v2",
					 info, ARRAY_SIZE(info));
	if (ret)
		return sysfs_emit(buf, "ccci,modem_info_v2 missing (%d)\n", ret);

	return sysfs_emit(buf,
			  "words: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n"
			  "base_addr=%08x%08x size=0x%x err_no=%d version=%d tag_num=%d ld_flag=0x%x\n",
			  info[0], info[1], info[2], info[3], info[4], info[5],
			  info[6], info[7], info[8], info[9], info[10], info[11],
			  info[1], info[0], info[2], (s32)info[3], (s32)info[4],
			  (s32)info[5], info[6]);
}
static DEVICE_ATTR_RO(lk_info);

static struct attribute *ccci_mini_attrs[] = {
	&dev_attr_boot.attr,
	&dev_attr_pll.attr,
	&dev_attr_go.attr,
	&dev_attr_status.attr,
	&dev_attr_lk_info.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ccci_mini);

/* --------------------------- probe ----------------------------- */

static int ccci_mini_probe(struct platform_device *pdev)
{
	struct ccci_mini *c;
	struct device *dev = &pdev->dev;
	u32 val = 0;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;

	c->cldma = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(c->cldma))
		return PTR_ERR(c->cldma);
	c->cldma_misc = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(c->cldma_misc))
		return PTR_ERR(c->cldma_misc);
	c->ccif_ap = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(c->ccif_ap))
		return PTR_ERR(c->ccif_ap);
	c->ccif_md = devm_platform_ioremap_resource(pdev, 3);
	if (IS_ERR(c->ccif_md))
		return PTR_ERR(c->ccif_md);

	c->infracfg = devm_ioremap(dev, INFRA_AO_BASE, 0x1000);
	c->topckgen = devm_ioremap(dev, TOPCKGEN_BASE, 0x1000);
	c->apmixed = devm_ioremap(dev, APMIXED_BASE, 0x1000);
	c->spm = devm_ioremap(dev, SPM_BASE, 0x1000);
	c->md_pll = devm_ioremap(dev, MD_PLLMIXED_BASE, 0x1000);
	c->md_clksw = devm_ioremap(dev, MD_CLKSW_BASE, 0x1000);
	c->md_global = devm_ioremap(dev, MD_GLOBAL_CON0, 0x4);
	c->md_boot_vec = devm_ioremap(dev, MD_BOOT_VECTOR_EN, 0x4);
	c->md_rgu = devm_ioremap(dev, MD_RGU_BASE, 0x4);
	if (!c->infracfg || !c->topckgen || !c->apmixed || !c->spm ||
	    !c->md_pll || !c->md_clksw || !c->md_global ||
	    !c->md_boot_vec || !c->md_rgu)
		return -ENOMEM;

	c->clk_md26m = devm_clk_get(dev, "md-26m");
	if (IS_ERR(c->clk_md26m)) {
		dev_warn(dev, "no md-26m clock: %ld\n",
			 PTR_ERR(c->clk_md26m));
		c->clk_md26m = NULL;
	}
	c->clk_md32k = devm_clk_get(dev, "md-32k");
	if (IS_ERR(c->clk_md32k)) {
		dev_warn(dev, "no md-32k clock: %ld\n",
			 PTR_ERR(c->clk_md32k));
		c->clk_md32k = NULL;
	}

	platform_set_drvdata(pdev, c);

	of_property_read_u32(dev->of_node, "mediatek,md_generation", &val);
	dev_info(dev, "ccci-mini M1 ready (md_generation=0x%x, md1_on=%d)\n",
		 val, ck_md1_on(c));

	if (autoboot || of_property_read_bool(dev->of_node, "mediatek,autoboot")) {
		int ret = ck_ap_prepare(c);

		if (ret)
			dev_err(dev, "autoboot prepare failed: %d\n", ret);
		else if (ck_md1_on(c) && !ck_md_pll_init(c)) {
			c->pll_done = true;
			if (!ck_let_md_go(c))
				ck_wait_hs1(c, 3000, NULL, NULL);
		}
	}

	return 0;
}

static const struct of_device_id ccci_mini_of_match[] = {
	{ .compatible = "mediatek,mddriver-mt6765" },
	{ .compatible = "mediatek,mddriver" },
	{ }
};
MODULE_DEVICE_TABLE(of, ccci_mini_of_match);

static struct platform_driver ccci_mini_driver = {
	.probe = ccci_mini_probe,
	.driver = {
		.name = "ccci-mini",
		.of_match_table = ccci_mini_of_match,
		.dev_groups = ccci_mini_groups,
	},
};
module_platform_driver(ccci_mini_driver);

MODULE_DESCRIPTION("Minimal MediaTek CCCI modem control (M1)");
MODULE_LICENSE("GPL");
