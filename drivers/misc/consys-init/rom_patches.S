// SPDX-License-Identifier: GPL-2.0
/*
 * MT6765 CONSYS ROM/RAM patch blobs, linked directly into the driver.
 *
 * No request_firmware(), no /lib/firmware, no mounted rootfs: the driver
 * probe runs before userland exists, so the bytes have to live in the kernel
 * image itself.  Paths are relative to the kernel build directory.
 */
	.section .rodata, "a"
	.balign 4

	.globl consys_rom_patch_bt
	.type consys_rom_patch_bt, %object
consys_rom_patch_bt:
	.incbin "firmware/soc1_0_ram_bt_1_1_hdr.bin"
	.globl consys_rom_patch_bt_end
	.type consys_rom_patch_bt_end, %object
consys_rom_patch_bt_end:
	.size consys_rom_patch_bt, consys_rom_patch_bt_end - consys_rom_patch_bt

	.balign 4

	.globl consys_rom_patch_wifi
	.type consys_rom_patch_wifi, %object
consys_rom_patch_wifi:
	.incbin "firmware/soc1_0_ram_wifi_1_1_hdr.bin"
	.globl consys_rom_patch_wifi_end
	.type consys_rom_patch_wifi_end, %object
consys_rom_patch_wifi_end:
	.size consys_rom_patch_wifi, consys_rom_patch_wifi_end - consys_rom_patch_wifi

	.balign 4

	.globl consys_rom_patch_mcu
	.type consys_rom_patch_mcu, %object
consys_rom_patch_mcu:
	.incbin "firmware/soc1_0_ram_mcu_1_1_hdr.bin"
	.globl consys_rom_patch_mcu_end
	.type consys_rom_patch_mcu_end, %object
consys_rom_patch_mcu_end:
	.size consys_rom_patch_mcu, consys_rom_patch_mcu_end - consys_rom_patch_mcu
