// SPDX-License-Identifier: GPL-2.0
/*
 * MT6765 Wi-Fi RAM code linked into the driver as a fallback.
 *
 * request_firmware("mediatek/consys/WIFI_RAM_CODE_soc1_0_1_1.bin") is tried
 * first; this copy is used when no firmware file is available.  Path is
 * relative to the kernel build directory.
 */
	.section .rodata, "a"
	.balign 4

	.globl wifi_ram_code
	.type wifi_ram_code, %object
wifi_ram_code:
	.incbin "firmware/wifi/WIFI_RAM_CODE_soc1_0_1_1.bin"
	.globl wifi_ram_code_end
	.type wifi_ram_code_end, %object
wifi_ram_code_end:
	.size wifi_ram_code, wifi_ram_code_end - wifi_ram_code
