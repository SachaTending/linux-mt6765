// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal MT6765 CONSYS startup driver.
 *
 * This is deliberately a platform/HW bring-up driver, not a WMT replacement.
 * It performs the active raw register actions described in
 * out/12-register-level-startup.md: EMI carveout setup, regulators, A-Die
 * pinmux/drive, reset/clock, chip-ID gate, ROM_DELSEL/SW_IRQ, reset release,
 * readiness poll and the gps_lna_state_init pinctrl state.
 *
 * The ROM/RAM patches are linked into this driver with .incbin (see
 * rom_patches.S) and copied to EMI before reset deassert.  It does NOT
 * implement WMT/STP, create /dev nodes or bring up the Wi-Fi data plane.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/types.h>

/* Set only after a successful startup in this boot; WFDL defers until true.
 * The MCU ready value can survive a warm reboot, so it is not sufficient. */
bool consys_init_ready;
EXPORT_SYMBOL_GPL(consys_init_ready);

/* Register offsets from out/12-register-level-startup.md. */
#define CONSYS_MCU_HW_ID_OFFSET		0x000
#define CONSYS_MCU_FW_ID_OFFSET		0x004
#define CONSYS_MCU_ROM_DELSEL_OFFSET	0x114
#define CONSYS_MCU_SW_IRQ_OFFSET	0x150
#define CONSYS_MCU_READY_OFFSET		0x600
#define CONSYS_MCU_DIAG_OFFSET		0x16c

#define CONSYS_TOP_MISC_OFF_IP_VER_OFFSET	0x010
#define CONSYS_TOP_MISC_OFF_CONF_ID_OFFSET	0x01c

#define CONSYS_AP_RGU_SW_RST_OFFSET	0x018
#define CONSYS_AP_RGU_SW_RST_BIT	BIT(12)
#define CONSYS_AP_RGU_RST_KEY		(0x88 << 24)

/* [CODE] Vendor mt6765.c:607,712 toggles conn_clk_dis (AP-to-CONNSYS bus clock
 * gate) at SPM TOP1_PWR_CTRL bit 4. This is separate from the optional CCF
 * "conn" clock. */
#define CONSYS_SPM_TOP1_PWR_CTRL_OFFSET	0x32c
#define CONSYS_SPM_CONN_CLK_DIS_BIT	BIT(4)

#define CONSYS_TOPCKGEN_EMI_REMAP_OFFSET		0x380
#define CONSYS_TOPCKGEN_EMI_PERI_REMAP_OFFSET	0x388
#define CONSYS_PERISYS_PHYS			0x10003000

#define CONSYS_ADIE_PINMUX_OFFSET_1	0x3f0
#define CONSYS_ADIE_PINMUX_MASK_1	0xffffff88
#define CONSYS_ADIE_PINMUX_VALUE_1	0x00000011
#define CONSYS_ADIE_PINMUX_OFFSET_2	0x3e0
#define CONSYS_ADIE_PINMUX_MASK_2	0x8888888f
#define CONSYS_ADIE_PINMUX_VALUE_2	0x11111110

#define CONSYS_ADIE_DRV_OFFSET_1	0x000
#define CONSYS_ADIE_DRV_MASK_1		0xc703ffff
#define CONSYS_ADIE_DRV_VALUE_1		0x08240000
#define CONSYS_ADIE_DRV_OFFSET_2	0x010
#define CONSYS_ADIE_DRV_MASK_2		0xfffffff8
#define CONSYS_ADIE_DRV_VALUE_2		0x00000001

#define CONSYS_ADIE_PINMUX_SIZE		SZ_4K
#define CONSYS_ADIE_DRV_SIZE		SZ_256

#define CONSYS_EMI_COREDUMP_OFFSET	0x68000
#define CONSYS_EMI_COREDUMP_SIZE	(96 * 1024)
#define CONSYS_EMI_DUMP_HEADER_SIZE	0x400
#define CONSYS_EMI_PAGED_DUMP_OFFSET	0x8400
#define CONSYS_EMI_PAGED_DUMP_SIZE	0x8000

#define CONSYS_IP_VERSION_EXPECTED	0x10020300
#define CONSYS_READY_EXPECTED		0x1d1e
#define CONSYS_SW_IRQ_EMI_BITS		(BIT(0) | BIT(15) | BIT(21))

#define CONSYS_CHIPID_RETRIES		10
#define CONSYS_READY_RETRIES		10
#define CONSYS_POLL_SLEEP_MS		20

#define CONSYS_ROM_PATCH_HEADER_SIZE	48
#define CONSYS_ROM_PATCH_BUILD_TIME_SIZE	16
#define CONSYS_ROM_PATCH_EMI_BT_BUILD_TIME	0x68300
#define CONSYS_ROM_PATCH_EMI_WIFI_BUILD_TIME	0x68310
#define CONSYS_ROM_PATCH_EMI_WMT_BUILD_TIME	0x68320

#define DEFAULT_ADIE_PINMUX_PHYS	0x10005000ULL
#define DEFAULT_ADIE_DRV_PHYS		0x10002c00ULL

struct consys_init {
	struct device *dev;

	void __iomem *mcu;		/* DT reg index 0 */
	void __iomem *ap_rgu;		/* DT reg index 1 */
	void __iomem *topckgen;		/* DT reg index 2 */
	void __iomem *spm;		/* DT reg index 3 */
	void __iomem *hif_on;		/* DT reg index 4 */
	void __iomem *top_misc_off;	/* DT reg index 5 */
	void __iomem *cfg_on;		/* DT reg index 6 */
	void __iomem *top_misc_on;	/* DT reg index 8 */
	void __iomem *pdma;		/* DT reg index 9 */
	void __iomem *infracfg;		/* DT reg index 12 */

	void __iomem *emi;
	phys_addr_t emi_phys;
	size_t emi_size;

	void __iomem *adie_pinmux;
	void __iomem *adie_drv;

	struct clk *clk;
	struct regulator *vcn18;
	struct regulator *vcn28;
	struct regulator *vcn33_bt;

	struct pinctrl *pctl;
	struct pinctrl_state *gps_lna_init;

	bool rom_patch_loaded;
};

static void __iomem *consys_map_dt_reg(struct platform_device *pdev,
				       unsigned int index, const char *name,
				       bool required)
{
	struct resource *res;
	void __iomem *base;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	if (!res) {
		if (required)
			dev_err(&pdev->dev, "missing DT reg[%u] (%s)\n", index, name);
		else
			dev_dbg(&pdev->dev, "optional DT reg[%u] (%s) absent\n",
				index, name);
		return required ? ERR_PTR(-ENOENT) : NULL;
	}

	/*
	 * These DT ranges overlap regions already claimed by watchdog/scpsys.
	 * devm_ioremap_resource() would fail with -EBUSY, so map without
	 * requesting the memory region, like the vendor driver does.
	 */
	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base) {
		dev_err(&pdev->dev, "cannot map DT reg[%u] (%s)\n", index, name);
		return ERR_PTR(-ENOMEM);
	}
	return base;
}

static int consys_get_emi_region(struct consys_init *c)
{
	struct device_node *np = c->dev->of_node;
	struct device_node *region;
	struct resource res;
	int ret;

	region = of_parse_phandle(np, "memory-region", 0);
	if (!region) {
		dev_err(c->dev, "missing memory-region phandle\n");
		return -ENOENT;
	}

	ret = of_address_to_resource(region, 0, &res);
	of_node_put(region);
	if (ret) {
		dev_err(c->dev, "cannot decode memory-region: %d\n", ret);
		return ret;
	}

	c->emi_phys = res.start;
	c->emi_size = resource_size(&res);
	if (!c->emi_size) {
		dev_err(c->dev, "empty memory-region\n");
		return -EINVAL;
	}

	c->emi = devm_ioremap(c->dev, c->emi_phys, c->emi_size);
	if (!c->emi) {
		dev_err(c->dev, "cannot ioremap EMI region %pa/%zu\n",
			&c->emi_phys, c->emi_size);
		return -ENOMEM;
	}

	{
		phys_addr_t end = c->emi_phys + c->emi_size - 1;

		dev_info(c->dev, "EMI region %pa..%pa (%zu bytes)\n",
			 &c->emi_phys, &end, c->emi_size);
	}
	return 0;
}

static int consys_map_adie(struct consys_init *c)
{
	struct device_node *np = c->dev->of_node;
	u64 pinmux_phys = DEFAULT_ADIE_PINMUX_PHYS;
	u64 drv_phys = DEFAULT_ADIE_DRV_PHYS;

	of_property_read_u64(np, "mediatek,adie-pinmux-base", &pinmux_phys);
	of_property_read_u64(np, "mediatek,adie-drv-base", &drv_phys);

	c->adie_pinmux = devm_ioremap(c->dev, (phys_addr_t)pinmux_phys,
				     CONSYS_ADIE_PINMUX_SIZE);
	if (!c->adie_pinmux) {
		dev_err(c->dev, "cannot ioremap A-Die pinmux %llx\n", pinmux_phys);
		return -ENOMEM;
	}

	c->adie_drv = devm_ioremap(c->dev, (phys_addr_t)drv_phys,
				  CONSYS_ADIE_DRV_SIZE);
	if (!c->adie_drv) {
		dev_err(c->dev, "cannot ioremap A-Die driving %llx\n", drv_phys);
		return -ENOMEM;
	}

	return 0;
}

static int consys_get_clock(struct consys_init *c)
{
	c->clk = devm_clk_get(c->dev, "conn");
	if (IS_ERR(c->clk)) {
		long err = PTR_ERR(c->clk);

		c->clk = NULL;
		if (err == -ENOENT) {
			dev_warn(c->dev, "no \"conn\" clock; continuing\n");
			return 0;
		}
		dev_err(c->dev, "cannot get \"conn\" clock: %ld\n", err);
		return err;
	}
	return 0;
}

static int consys_enable_regulator(struct consys_init *c,
				   struct regulator **out,
				   const char *name, int uV)
{
	struct regulator *reg;
	int ret;

	reg = devm_regulator_get_optional(c->dev, name);
	if (IS_ERR(reg)) {
		long err = PTR_ERR(reg);

		if (err == -ENODEV) {
			dev_warn(c->dev, "optional regulator %s absent\n", name);
			*out = NULL;
			return 0;
		}
		dev_err(c->dev, "cannot get regulator %s: %ld\n", name, err);
		return err;
	}

	ret = regulator_set_voltage(reg, uV, uV);
	if (ret)
		dev_warn(c->dev, "cannot set %s to %d uV: %d\n", name, uV, ret);

	ret = regulator_enable(reg);
	if (ret) {
		dev_err(c->dev, "cannot enable %s: %d\n", name, ret);
		return ret;
	}

	*out = reg;
	return 0;
}

static void consys_clear_emi(struct consys_init *c)
{
	void __iomem *dump = c->emi + CONSYS_EMI_COREDUMP_OFFSET;

	memset_io(c->emi, 0, c->emi_size);
	memset_io(dump, 0, CONSYS_EMI_COREDUMP_SIZE);
	memset_io(dump, 0, CONSYS_EMI_DUMP_HEADER_SIZE);
	memset_io(dump + CONSYS_EMI_PAGED_DUMP_OFFSET, 0,
		  CONSYS_EMI_PAGED_DUMP_SIZE);
}

static void consys_program_emi_remap(struct consys_init *c)
{
	u32 val;

	val = readl(c->topckgen + CONSYS_TOPCKGEN_EMI_REMAP_OFFSET);
	val = (val & 0xfffff000) | ((c->emi_phys >> 24) & 0xfff);
	writel(val, c->topckgen + CONSYS_TOPCKGEN_EMI_REMAP_OFFSET);

	val = readl(c->topckgen + CONSYS_TOPCKGEN_EMI_PERI_REMAP_OFFSET);
	val = (val & 0xf000ffff) |
	      (((CONSYS_PERISYS_PHYS >> 24) & 0xfff) << 16);
	writel(val, c->topckgen + CONSYS_TOPCKGEN_EMI_PERI_REMAP_OFFSET);
}

static void consys_set_if_pinmux(struct consys_init *c)
{
	u32 val;

	val = readl(c->adie_pinmux + CONSYS_ADIE_PINMUX_OFFSET_1);
	writel((val & CONSYS_ADIE_PINMUX_MASK_1) | CONSYS_ADIE_PINMUX_VALUE_1,
	       c->adie_pinmux + CONSYS_ADIE_PINMUX_OFFSET_1);

	val = readl(c->adie_pinmux + CONSYS_ADIE_PINMUX_OFFSET_2);
	writel((val & CONSYS_ADIE_PINMUX_MASK_2) | CONSYS_ADIE_PINMUX_VALUE_2,
	       c->adie_pinmux + CONSYS_ADIE_PINMUX_OFFSET_2);

	val = readl(c->adie_drv + CONSYS_ADIE_DRV_OFFSET_1);
	writel((val & CONSYS_ADIE_DRV_MASK_1) | CONSYS_ADIE_DRV_VALUE_1,
	       c->adie_drv + CONSYS_ADIE_DRV_OFFSET_1);

	val = readl(c->adie_drv + CONSYS_ADIE_DRV_OFFSET_2);
	writel((val & CONSYS_ADIE_DRV_MASK_2) | CONSYS_ADIE_DRV_VALUE_2,
	       c->adie_drv + CONSYS_ADIE_DRV_OFFSET_2);

	/* Vendor inserts 150 us after pinmux setup before VCN28. */
	udelay(150);
}

static void consys_set_reset(struct consys_init *c, bool assert)
{
	u32 val = readl(c->ap_rgu + CONSYS_AP_RGU_SW_RST_OFFSET);

	if (assert)
		val |= CONSYS_AP_RGU_SW_RST_BIT;
	else
		val &= ~CONSYS_AP_RGU_SW_RST_BIT;
	val |= CONSYS_AP_RGU_RST_KEY;

	writel(val, c->ap_rgu + CONSYS_AP_RGU_SW_RST_OFFSET);
}

static void consys_set_bus_clock(struct consys_init *c, bool enable)
{
	u32 val;

	if (!c->spm)
		return;

	val = readl(c->spm + CONSYS_SPM_TOP1_PWR_CTRL_OFFSET);
	if (enable)
		val &= ~CONSYS_SPM_CONN_CLK_DIS_BIT;
	else
		val |= CONSYS_SPM_CONN_CLK_DIS_BIT;
	writel(val, c->spm + CONSYS_SPM_TOP1_PWR_CTRL_OFFSET);
	if (enable)
		udelay(1);
}

static int consys_wait_ip_version(struct consys_init *c)
{
	int i;

	for (i = 0; i < CONSYS_CHIPID_RETRIES; i++) {
		u32 val = readl(c->top_misc_off + CONSYS_TOP_MISC_OFF_IP_VER_OFFSET);

		if (val == CONSYS_IP_VERSION_EXPECTED) {
			dev_info(c->dev, "IP version 0x%08x, HW 0x%04x, FW 0x%04x\n",
				 val,
				 readl(c->mcu + CONSYS_MCU_HW_ID_OFFSET) & 0xffff,
				 readl(c->mcu + CONSYS_MCU_FW_ID_OFFSET) & 0xffff);
			return 0;
		}
		msleep(CONSYS_POLL_SLEEP_MS);
	}

	dev_err(c->dev, "IP version timeout: last 0x%08x\n",
		readl(c->top_misc_off + CONSYS_TOP_MISC_OFF_IP_VER_OFFSET));
	return -ETIMEDOUT;
}

/*
 * The blobs are linked into the kernel image by rom_patches.S, so probe does
 * not depend on request_firmware(), /lib/firmware or a mounted rootfs.
 *
 * Vendor MT6765 path: mtk_wcn_soc_rom_patch_dwn() strips a 48-byte header,
 * copies the body to EMI at the offset encoded in header bytes 0x19/0x1a and
 * writes the 16-byte build timestamp to a type-specific EMI slot.  This is
 * done before reset deassert so mcu+0x600 can reach 0x1d1e.  No STP/launcher
 * handshake is needed for this step.
 */
struct consys_rom_patch_blob {
	const char *name;
	const u8 *start;
	const u8 *end;
};

extern const u8 consys_rom_patch_bt[], consys_rom_patch_bt_end[];
extern const u8 consys_rom_patch_wifi[], consys_rom_patch_wifi_end[];
extern const u8 consys_rom_patch_mcu[], consys_rom_patch_mcu_end[];

static const struct consys_rom_patch_blob consys_rom_patches[] = {
	{ "bt",   consys_rom_patch_bt,   consys_rom_patch_bt_end },
	{ "wifi", consys_rom_patch_wifi, consys_rom_patch_wifi_end },
	{ "mcu",  consys_rom_patch_mcu,  consys_rom_patch_mcu_end },
};

static int consys_load_rom_patch(struct consys_init *c)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(consys_rom_patches); i++) {
		const struct consys_rom_patch_blob *p = &consys_rom_patches[i];
		const u8 *data = p->start;
		size_t size = p->end - p->start;
		u8 build_time[CONSYS_ROM_PATCH_BUILD_TIME_SIZE];
		size_t body_len;
		u32 emi_off, marker = 0;
		unsigned int type;

		if (size < CONSYS_ROM_PATCH_HEADER_SIZE ||
		    data[0x18] != 0x11 || data[0x1b] != 0xf0) {
			dev_err(c->dev, "%s: invalid ROM patch header\n", p->name);
			return -EINVAL;
		}

		type = data[0x1f];
		if (type > 4) {
			dev_err(c->dev, "%s: invalid ROM patch type %u\n",
				p->name, type);
			return -EINVAL;
		}

		emi_off = ((u32)data[0x1a] << 16) |
			  ((u32)data[0x19] << 8);
		body_len = size - CONSYS_ROM_PATCH_HEADER_SIZE;
		if ((u64)emi_off + body_len > c->emi_size) {
			dev_err(c->dev, "%s: patch too big for EMI region\n",
				p->name);
			return -EINVAL;
		}

		memcpy(build_time, data, sizeof(build_time));
		build_time[sizeof(build_time) - 1] = '\0';

		dev_info(c->dev,
			 "ROM patch %s: type=%u emi_off=0x%x size=0x%zx build=%.16s\n",
			 p->name, type, emi_off, body_len, build_time);

		memcpy_toio(c->emi + emi_off,
			    data + CONSYS_ROM_PATCH_HEADER_SIZE, body_len);

		if (type == 0)
			marker = CONSYS_ROM_PATCH_EMI_BT_BUILD_TIME;
		else if (type == 3)
			marker = CONSYS_ROM_PATCH_EMI_WIFI_BUILD_TIME;
		else if (type == 4)
			marker = CONSYS_ROM_PATCH_EMI_WMT_BUILD_TIME;
		if (marker)
			memcpy_toio(c->emi + marker, build_time,
				    sizeof(build_time));

		c->rom_patch_loaded = true;
	}

	return 0;
}

static void consys_program_rom_bits(struct consys_init *c)
{
	u32 val;

	val = readl(c->mcu + CONSYS_MCU_ROM_DELSEL_OFFSET);
	val = (val & 0xffff0000) | 0x17;
	writel(val, c->mcu + CONSYS_MCU_ROM_DELSEL_OFFSET);

	val = readl(c->mcu + CONSYS_MCU_SW_IRQ_OFFSET);
	writel(val | CONSYS_SW_IRQ_EMI_BITS,
	       c->mcu + CONSYS_MCU_SW_IRQ_OFFSET);
}

static int consys_wait_ready(struct consys_init *c)
{
	int i;

	for (i = 0; i < CONSYS_READY_RETRIES; i++) {
		if (readl(c->mcu + CONSYS_MCU_READY_OFFSET) == CONSYS_READY_EXPECTED)
			return 0;
		msleep(CONSYS_POLL_SLEEP_MS);
	}

	dev_err(c->dev,
		"ready timeout: mcu+0x600=0x%08x, mcu+0x16c=0x%08x, hif+0x104=0x%08x\n",
		readl(c->mcu + CONSYS_MCU_READY_OFFSET),
		readl(c->mcu + CONSYS_MCU_DIAG_OFFSET),
		c->hif_on ? readl(c->hif_on + 0x104) : 0);
	return -ETIMEDOUT;
}

static int consys_select_gps_lna_init(struct consys_init *c)
{
	c->pctl = devm_pinctrl_get(c->dev);
	if (IS_ERR(c->pctl)) {
		dev_warn(c->dev, "no pinctrl handle: %ld\n", PTR_ERR(c->pctl));
		c->pctl = NULL;
		return 0;
	}

	c->gps_lna_init = pinctrl_lookup_state(c->pctl, "gps_lna_state_init");
	if (IS_ERR(c->gps_lna_init)) {
		dev_warn(c->dev, "gps_lna_state_init not found: %ld\n",
			 PTR_ERR(c->gps_lna_init));
		c->gps_lna_init = NULL;
		return 0;
	}

	pinctrl_select_state(c->pctl, c->gps_lna_init);
	return 0;
}

static int consys_probe(struct platform_device *pdev)
{
	struct consys_init *c;
	bool ext_ldo;
	int ret;
	void __iomem *base;

	consys_init_ready = false;

	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = &pdev->dev;

	/* Mandatory DT bases; see out/09-registers.md and out/12-*.md. */
	base = consys_map_dt_reg(pdev, 0, "mcu_base", true);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->mcu = base;

	base = consys_map_dt_reg(pdev, 1, "ap_rgu_base", true);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->ap_rgu = base;

	base = consys_map_dt_reg(pdev, 2, "topckgen_base", true);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->topckgen = base;

	base = consys_map_dt_reg(pdev, 3, "spm_base", false);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->spm = base;

	base = consys_map_dt_reg(pdev, 4, "mcu_conn_hif_on_base", false);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->hif_on = base;

	base = consys_map_dt_reg(pdev, 5, "mcu_top_misc_off_base", true);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->top_misc_off = base;

	base = consys_map_dt_reg(pdev, 6, "mcu_cfg_on_base", false);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->cfg_on = base;

	base = consys_map_dt_reg(pdev, 8, "mcu_top_misc_on_base", false);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->top_misc_on = base;

	base = consys_map_dt_reg(pdev, 9, "mcu_conn_hif_pdma_base", false);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->pdma = base;

	base = consys_map_dt_reg(pdev, 12, "infracfg_reg_base", false);
	if (IS_ERR(base))
		return PTR_ERR(base);
	c->infracfg = base;

	ret = consys_get_emi_region(c);
	if (ret)
		return ret;

	ret = consys_map_adie(c);
	if (ret)
		return ret;

	ret = consys_get_clock(c);
	if (ret)
		return ret;

	ret = consys_enable_regulator(c, &c->vcn18, "vcn18", 1800000);
	if (ret)
		return ret;

	ext_ldo = of_property_read_bool(pdev->dev.of_node, "mediatek,ext-ldo");
	if (!ext_ldo) {
		ret = consys_enable_regulator(c, &c->vcn33_bt, "vcn33_bt",
					      3300000);
		if (ret)
			goto err_disable_vcn18;
	}

	consys_clear_emi(c);
	consys_program_emi_remap(c);
	consys_set_if_pinmux(c);

	ret = consys_enable_regulator(c, &c->vcn28, "vcn28", 2800000);
	if (ret)
		goto err_disable_vcn33;

	consys_set_reset(c, true);

	if (c->clk) {
		ret = clk_prepare_enable(c->clk);
		if (ret) {
			dev_err(c->dev, "cannot enable \"conn\" clock: %d\n", ret);
			goto err_disable_vcn33;
		}
	}

	/* [CODE] Vendor mt6765: clear conn_clk_dis bit4 @ SPM TOP1_PWR_CTRL. */
	consys_set_bus_clock(c, true);

	ret = consys_wait_ip_version(c);
	if (ret)
		goto err_disable_clk;

	ret = consys_load_rom_patch(c);
	if (ret)
		goto err_disable_clk;

	consys_program_rom_bits(c);

	consys_set_reset(c, false);
	ret = consys_wait_ready(c);
	if (ret)
		goto err_disable_clk;

	consys_select_gps_lna_init(c);

	dev_info(c->dev, "CONSYS hardware startup complete (%s)\n",
		 c->rom_patch_loaded ? "ROM patch loaded" :
				       "no ROM patch loaded");
	consys_init_ready = true;
	platform_set_drvdata(pdev, c);
	return 0;

err_disable_clk:
	consys_set_reset(c, true);
	consys_set_bus_clock(c, false);
	if (c->clk)
		clk_disable_unprepare(c->clk);
err_disable_vcn33:
	if (c->vcn28)
		regulator_disable(c->vcn28);
	if (c->vcn33_bt)
		regulator_disable(c->vcn33_bt);
err_disable_vcn18:
	if (c->vcn18)
		regulator_disable(c->vcn18);
	return ret;
}

static void consys_remove(struct platform_device *pdev)
{
	struct consys_init *c = platform_get_drvdata(pdev);

	if (!c)
		return;

	consys_init_ready = false;

	/* Vendor selects gps_lna_state_init again on power-off. */
	if (c->pctl && c->gps_lna_init)
		pinctrl_select_state(c->pctl, c->gps_lna_init);

	consys_set_reset(c, true);
	consys_set_bus_clock(c, false);

	if (c->clk)
		clk_disable_unprepare(c->clk);
	if (c->vcn28)
		regulator_disable(c->vcn28);
	if (c->vcn33_bt)
		regulator_disable(c->vcn33_bt);
	if (c->vcn18)
		regulator_disable(c->vcn18);
}

static const struct of_device_id consys_of_match[] = {
	{ .compatible = "mediatek,mt6765-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, consys_of_match);

static struct platform_driver consys_driver = {
	.probe = consys_probe,
	.remove = consys_remove,
	.driver = {
		.name = "consys-init-mt6765",
		.of_match_table = consys_of_match,
	},
};
module_platform_driver(consys_driver);

MODULE_DESCRIPTION("Minimal MT6765 CONSYS hardware startup driver");
MODULE_AUTHOR("Generated from out/12-register-level-startup.md");
MODULE_LICENSE("GPL v2");
