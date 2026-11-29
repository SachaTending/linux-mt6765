# Minimal MT6765 CONSYS startup driver

This directory contains a small Linux platform driver that performs the
hardware-only part of CONSYS bring-up described in
[../../../../out/12-register-level-startup.md](../../../../out/12-register-level-startup.md).

It is a test driver, not a replacement for MediaTek WMT:

- it clears and remaps the reserved EMI carveout;
- enables `vcn18`, `vcn28` and optionally `vcn33_bt`;
- applies the raw A-Die pinmux/drive RMWs;
- asserts and releases the CONSYS CPU reset with the vendor key;
- enables the `conn` clock;
- gates on IP version `0x10020300`;
- writes `ROM_DELSEL=0x17` and `SW_IRQ` bits 0/15/21;
- polls `mcu_base+0x600` for `0x1d1e`;
- selects `gps_lna_state_init`.

It does **not** download the ROM patch, implement WMT/STP, create `/dev`
nodes or start the Wi-Fi data path. Expect the hardware to become ready, not
`wlan0`.

[Back to documentation index](../../../../out/README.md)

## Files

| File | Purpose |
| --- | --- |
| `consys-init.c` | platform driver implementation |
| `Kconfig` | build symbol `CONSYS_INIT_MT6765` |
| `Makefile` | kbuild glue |

## Integration into a Linux kernel tree

This copy is already integrated into `linux-mt6765`:

- source: `drivers/misc/consys-init/`
- Kconfig: `source "drivers/misc/consys-init/Kconfig"` in `drivers/misc/Kconfig`
- Makefile: `obj-$(CONFIG_CONSYS_INIT_MT6765) += consys-init/` in `drivers/misc/Makefile`

`uniLoader` is a bootloader and has no Linux kernel source to patch.

Enable it with `CONFIG_CONSYS_INIT_MT6765=y` (or `=m` if you load it from an
initramfs). Required kernel features: `OF`, `HAS_IOMEM`, `COMMON_CLK`,
`REGULATOR`, `PINCTRL`.

### Build check against `linux-mt6765`

The local `linux-mt6765` clone (`mt6765-devel` @ `22b4320e4`, Linux `7.1.0`)
compiles this driver as an arm64 module. These commands reuse the existing
`.config`:

```sh
make -C linux-mt6765 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- modules_prepare
make -C linux-mt6765 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
  M=$PWD/driver/consys-init CONFIG_CONSYS_INIT_MT6765=m \
  KBUILD_MODPOST_WARN=1 modules
```

`KBUILD_MODPOST_WARN=1` is only needed when the kernel itself has not been
fully built, so `Module.symvers` is absent. Device trees also build cleanly:

```sh
make -C linux-mt6765 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- dtbs
```

`mt6762g-xiaomi-dandelion.dts` is a close board-level reference for the
MT6762/MT6765 family and includes `mt6765.dtsi`. Its unpatched `mt6765.dtsi`
has an eMMC clock bug: `CLK_TOP_MSDC50_0` and `CLK_TOP_MSDC30_1` are passed
through `&infracfg` instead of `&topckgen`. This checkout has been patched to
use:

```dts
clocks = <&topckgen CLK_TOP_MSDC50_0>,
         <&infracfg CLK_IFR_MSDC0>,
         <&infracfg CLK_IFR_MSDC0_SRC>;
```

with the equivalent `mmc1` fix using `CLK_TOP_MSDC30_1`.

## Device Tree example

Use the real bases from your MT6765 kernel DTS. The checked-out tree has
`mt6765.dtsi` but still has no `mediatek,mt6765-consys` node, so a board DTS or
overlay must provide one. The `0x180c0000` value below is a placeholder for reg
index 5 because the pinned source does not define a fixed physical address for
`mcu_top_misc_off_base`.

```dts
/ {
	reserved-memory {
		#address-cells = <1>;
		#size-cells = <1>;
		ranges;

		consys_mem: consys@50000000 {
			reg = <0x50000000 0x200000>;
			no-map;
		};
	};

	consys@18002000 {
		compatible = "mediatek,mt6765-consys";

		/*
		 * DT reg indices must match out/09-registers.md:
		 * 0 mcu, 1 ap_rgu, 2 topckgen, 3 spm, 4 hif_on,
		 * 5 mcu_top_misc_off.  Index 7 is unused by the vendor.
		 */
		reg = <0x18002000 0x1000>,   /* 0: mcu_base */
		      <0x10007000 0x1000>,   /* 1: ap_rgu_base */
		      <0x10001000 0x1000>,   /* 2: topckgen_base */
		      <0x10006000 0x1000>,   /* 3: spm_base */
		      <0x18007000 0x1000>,   /* 4: mcu_conn_hif_on_base */
		      <0x180c0000 0x1000>;   /* 5: mcu_top_misc_off_base */

		memory-region = <&consys_mem>;

		/* Use the real clock ID/consumer name from your kernel. */
		clocks = <&topckgen CLK_TOP_CONN>;
		clock-names = "conn";

		vcn18-supply = <&mt6357_vcn18>;
		vcn28-supply = <&mt6357_vcn28>;
		vcn33-bt-supply = <&mt6357_vcn33_bt>;

		/* Defaults match the vendor literals if omitted. */
		mediatek,adie-pinmux-base = /bits/ 64 <0x10005000>;
		mediatek,adie-drv-base = /bits/ 64 <0x10002c00>;

		/* Set this if your board has an external 3.3 V LDO. */
		/* mediatek,ext-ldo; */
	};
};
```

If you add optional reg indices 8, 9 or 12, insert placeholder entries for
the gaps so the indices still line up with `out/09-registers.md`.

pinctrl must provide `gps_lna_state_init`. `gps_lna_state_oh` is not used by
this driver. This assumes the non-MT6306 branch described in
[../../../../out/12-register-level-startup.md](../../../../out/12-register-level-startup.md).

## Expected boot log

```text
consys-init-mt6765: EMI region 0x50000000..0x501fffff (2097152 bytes)
consys-init-mt6765: IP version 0x10020300, HW 0x...., FW 0x....
consys-init-mt6765: CONSYS hardware startup complete (no ROM patch loaded)
```

On timeout the driver logs the last IP-version or ready value plus diagnostic
registers `mcu+0x16c` and `hif_on+0x104`.

## Quick verification

```sh
dmesg | grep consys-init

# CONSYS CPU reset should be deasserted: bit 12 clear, key 0x88 in bits 31:24.
devmem2 0x10007018

# HW/FW IDs.
devmem2 0x18002000
devmem2 0x18002004

# Ready value.
devmem2 0x18002600          # expected 0x1d1e

# A-Die pinmux/driving written by this driver.
devmem2 0x100053F0
devmem2 0x100053E0
devmem2 0x10002C00
devmem2 0x10002C10

# EMI remap.
devmem2 0x10001380
devmem2 0x10001388
```

## Deliberately omitted

| Item | Reason |
| --- | --- |
| ROM patch download | Needs the launcher `srh_rom_patch`/`srh_patch` handshake from `out/10-stp-read-write.md` |
| WMT/STP device nodes | This is only the platform/HW layer |
| EMI MPU protection | Requires vendor `emi_mpu_set_protection()` API |
| VCN28 HW-control PMIC regmap | Regulator API only; PMIC register details are outside the kernel tree |
| Co-clock, JTAG, PDMA, AFE | Inactive on the default path; see section 12.7 of the startup doc |
| Wi-Fi gen4m/AXI data plane | Separate from CONSYS startup; see `../../../../out/11-wifi.md` |
