# Linux for MT6765
This is a fork of evilMyQueen's kernel, with working emmc and slopped PoC consys driver

# Current state of wifi
so, it works, kinda

it connects, and can even send/receive packets

fun fact: the driver for this was written using opencode free tier

# How to compile
```
make -j$(nproc) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- blossom_defconfig
make -j$(nproc) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
```
As a result you should get a kernel at arch/arm64/boot/Image(.gz) and dtb at arch/arm64/boot/dts/mediate/mt6762g-dandelion.dtb

# Credits
[evilMyQueen](https://github.com/evilMyQueen/) for the mainline kernel
