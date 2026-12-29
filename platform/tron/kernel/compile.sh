#!/bin/bash
# The compiling part of build.sh, without network: makes the finished tree /out/build/linux (source and .config) into
# the files of a release. Runs in the image from the Dockerfile beside it, also from the source archive of a release
# (its SOURCE.txt has the call). The paths are fixed: the resource image holds those of the logos.
#   compile.sh <compiler prefix> <build number> <time stamp> <jobs>
# Output in /out: boot.itb, modules.tar, Image, tron.dtb, config.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
export ARCH=arm64 CROSS_COMPILE=${1:?compiler prefix}
BUILD=${2:?build number}
EPOCH=${3:?time stamp}
JOBS=${4:?jobs}
# Fixed build stamps, so the same inputs give the same files.
export KBUILD_BUILD_TIMESTAMP="$(date -ud "@$EPOCH" '+%F %T UTC')" KBUILD_BUILD_USER=mowbite KBUILD_BUILD_HOST=build
export KBUILD_BUILD_VERSION=1 SOURCE_DATE_EPOCH=$EPOCH LC_ALL=C TZ=UTC
B=/out/build
L=$B/linux

cd "$L"
make -s EXTRAVERSION=-$BUILD rockchip/tron.dtb
make -s -j"$JOBS" EXTRAVERSION=-$BUILD Image modules 2> "$B/warnings.txt" ||
    { tail -n 30 "$B/warnings.txt" >&2; exit 1; }
make -s -j"$JOBS" EXTRAVERSION=-$BUILD INSTALL_MOD_PATH="$B/modroot" INSTALL_MOD_STRIP=1 modules_install
rm -f "$B"/modroot/lib/modules/*/build "$B"/modroot/lib/modules/*/source

# Resource image (device tree and the stock logos, as the vendor's) and the FIT.
cd "$B"
cp "$L/arch/arm64/boot/dts/rockchip/tron.dtb" "$L/arch/arm64/boot/Image" "$HERE/boot.its" .
gcc -O2 -o resource_tool "$L/scripts/resource_tool.c"
./resource_tool tron.dtb "$L/logo.bmp" "$L/logo_kernel.bmp" > /dev/null
mkimage -B 0x200 -E -p 0x800 -f boot.its /out/boot.itb > /dev/null
test "$(stat -c %s /out/boot.itb)" -lt $((256 * 1024 * 1024)) ||
    { echo "boot.itb larger than the boot partition" >&2; exit 1; }

cp Image tron.dtb /out/
cp "$L/.config" /out/config
tar --sort=name --mtime="@$EPOCH" --owner=0 --group=0 --numeric-owner -C modroot -cf /out/modules.tar lib
