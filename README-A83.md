# OPPO A83 (17101) — LineageOS 19.1 R6

Linux 4.9.337 for the MT6763 A83, using the A.40 firmware layout.
The first commit contains the Android Common android-4.9-q source tree
at f9b8314c64640cd10c7b14ce9d2a11a0dc02a941. The following commits
import the GS290/Volla BSP and apply the device changes.

## Build the kernel and device tree

Use a Linux host with GNU make, GCC, bc, bison, flex, Perl, Python 2.7
and OpenSSL 3 development files. R6 used the kernel.org GCC 10.3.0
nolibc toolchains for aarch64-linux and arm-linux-gnueabi.
Put both toolchains' bin directories on PATH. Run this Bash snippet from
the repository root. Adjust the OpenSSL paths for your distribution.

```bash
set -eu
export LC_ALL=C
out="$PWD/../out-a83-17101"
py=$(command -v python2)
export PATH="$(dirname "$py"):$PATH"
args=(O="$out" ARCH=arm64 CROSS_COMPILE=aarch64-linux-
      CROSS_COMPILE_ARM32=arm-linux-gnueabi- python="$py"
      'HOSTCFLAGS=-Wall -Wmissing-prototypes -Wstrict-prototypes -O2 -fomit-frame-pointer -std=gnu89 -fcommon'
      HOSTCFLAGS_extract-cert.o=-I/usr/include/openssl-3
      HOSTLOADLIBES_extract-cert=/usr/lib/libcrypto.so.3)
make "${args[@]}" a83_17101_defconfig
make "${args[@]}" -j12 Image.gz-dtb dtbs
```

The kernel with appended DTB is in
`../out-a83-17101/arch/arm64/boot/Image.gz-dtb`. The standalone DTB is
`dts/mediatek/a83_17101.dtb` under the same boot directory.
Package the kernel with a compatible A83 ramdisk and boot header before
flashing. Never write Image.gz-dtb directly to the boot partition.
