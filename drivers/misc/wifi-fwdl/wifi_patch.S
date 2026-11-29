// SPDX-License-Identifier: GPL-2.0
/*
 * MT6765 Wi-Fi patch, linked directly into the driver.
 *
 * No request_firmware(), no /lib/firmware, no mounted rootfs: probe runs
 * before userland exists.  Path is relative to the kernel build directory.
 */
	.section .rodata, "a"
	.balign 4

	.globl wifi_patch
	.type wifi_patch, %object
wifi_patch:
	.incbin "firmware/wifi/soc1_0_patch_mcu_1_1_hdr.bin"
	.globl wifi_patch_end
	.type wifi_patch_end, %object
wifi_patch_end:
	.size wifi_patch, wifi_patch_end - wifi_patch
