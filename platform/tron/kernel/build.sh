#!/bin/bash
# Builds the MowBite kernel of the Tron: the Rockchip source the vendor kernel comes from (rkr8, 5.10.209) with the
# patches and drivers beside this script, the vendor configuration (base.config) plus tron.config, the vendor device
# tree plus tron-overlay.dts, the vendor's compiler. Runs in a throwaway container of the image from the Dockerfile
# beside it (tag tron-kernel-build:2).
#   build.sh <vendor .dtb> <cache dir> <new output dir> [cpus]
# vendor .dtb: the fdt of the boot FIT in the owner's backup; it and the outputs that hold it stay private.
# cache dir: compiler and source (about 3 GB), kept between builds.
# Output: boot.itb (FIT as the vendor's: fdt, kernel, resource), modules.tar, Image, tron.dtb, config, System.map,
# config-diff.txt (against the vendor configuration), dt-diff.txt, build.txt (inputs and sums).
set -euo pipefail

SOURCE_URL=https://github.com/armbian/linux-rockchip
# Rockchip linux-5.10-gen-rkr8, the last Rockchip commit below the Armbian changes of the branch rk-5.10-rkr8.
SOURCE_COMMIT=e4e23512cba0fcc6548e21033180c141dd0b86c6
GCC_NAME=gcc-arm-10.3-2021.07-x86_64-aarch64-none-linux-gnu
GCC_URL=https://developer.arm.com/-/media/Files/downloads/gnu-a/10.3-2021.07/binrel/$GCC_NAME.tar.xz
GCC_SHA256=1e33d53dea59c8de823bbdfe0798280bdcd138636c7060da9d77a97ded095a84
RELEASE=5.10.209-mowbite
# Fixed build stamps, so the same inputs give the same files.
STAMP="2024-06-26 06:57:16 UTC"
EPOCH=1719385036

HERE=$(cd "$(dirname "$0")" && pwd)

if [ "${1:-}" != --inside ]; then
    VENDOR_DTB=$(realpath "${1:?vendor .dtb}")
    CACHE=$(realpath "${2:?cache dir}")
    OUT=${3:?new output dir}
    CPUS=${4:-2}
    test -f "$VENDOR_DTB"
    test ! -e "$OUT" || { echo "$OUT exists" >&2; exit 1; }
    mkdir -p "$CACHE" "$OUT"
    OUT=$(realpath "$OUT")
    if [ ! -d "$CACHE/$GCC_NAME" ]; then
        tar=$CACHE/$GCC_NAME.tar.xz
        test -f "$tar" || curl -fsSL -o "$tar" "$GCC_URL"
        echo "$GCC_SHA256  $tar" | sha256sum -c --quiet
        tar -xJf "$tar" -C "$CACHE"
    fi
    if ! git -C "$CACHE/linux.git" cat-file -e "$SOURCE_COMMIT^{commit}" 2>/dev/null; then
        git init -q --bare "$CACHE/linux.git"
        git -C "$CACHE/linux.git" fetch -q --depth 1 "$SOURCE_URL" "$SOURCE_COMMIT"
    fi
    exec docker run --rm --name "tron-kernel-$$" --cpus "$CPUS" --memory 6g --user "$(id -u):$(id -g)" \
        -v "$HERE:/kernel:ro" -v "$VENDOR_DTB:/vendor.dtb:ro" -v "$CACHE:/cache:ro" -v "$OUT:/out" \
        -e CPUS="$CPUS" tron-kernel-build:2 /kernel/build.sh --inside
fi

# Inside the container from here on.
export ARCH=arm64 CROSS_COMPILE=/cache/$GCC_NAME/bin/aarch64-none-linux-gnu-
export KBUILD_BUILD_TIMESTAMP="$STAMP" KBUILD_BUILD_USER=mowbite KBUILD_BUILD_HOST=build KBUILD_BUILD_VERSION=1
export SOURCE_DATE_EPOCH=$EPOCH LC_ALL=C TZ=UTC
B=/out/build
L=$B/linux
mkdir -p "$L"
git -C /cache/linux.git archive "$SOURCE_COMMIT" | tar -x -C "$L"
cd "$L"

# Own drivers, then the patches in order; git apply takes no fuzz, any mismatch stops the build.
cp -r /kernel/src/. .
shopt -s nullglob
for p in /kernel/patches/*.patch; do
    git apply "$p" || { echo "patch failed: ${p##*/}" >&2; exit 1; }
done

# Vendor configuration plus tron.config; every line of tron.config must hold afterwards.
cp /kernel/base.config arch/arm64/configs/tron_base_defconfig
make -s tron_base_defconfig
cp .config "$B/base.expanded"
scripts/kconfig/merge_config.sh -m -O . .config /kernel/tron.config > /dev/null
make -s olddefconfig
bad=0
while IFS= read -r line; do
    case "$line" in
    CONFIG_*) grep -qxF "$line" .config || { echo "not set as wanted: $line" >&2; bad=1; } ;;
    "# CONFIG_"*" is not set")
        opt=${line#\# }
        opt=${opt%% *}
        ! grep -q "^$opt=" .config || { echo "not off: $opt" >&2; bad=1; } ;;
    esac
done < /kernel/tron.config
test $bad = 0

make -s -j"$CPUS" Image modules 2> "$B/warnings.txt"
make -s -j"$CPUS" INSTALL_MOD_PATH="$B/modroot" INSTALL_MOD_STRIP=1 modules_install
test "$(cat include/config/kernel.release)" = "$RELEASE"
rm -f "$B/modroot/lib/modules/$RELEASE/build" "$B/modroot/lib/modules/$RELEASE/source"

# Device tree: vendor tree, overlay, then what an overlay cannot remove.
dtc -q -@ -I dts -O dtb -o "$B/tron-overlay.dtbo" /kernel/tron-overlay.dts
fdtoverlay -i /vendor.dtb -o /out/tron.dtb "$B/tron-overlay.dtbo"
fdtput -d /out/tron.dtb /gpio-keys autorepeat
dtc -q -s -I dtb -O dts /vendor.dtb > "$B/vendor.dts"
dtc -q -s -I dtb -O dts /out/tron.dtb > "$B/tron.dts"
diff "$B/vendor.dts" "$B/tron.dts" > /out/dt-diff.txt || true
diff -u /kernel/tron-dt.expect /out/dt-diff.txt >&2 || { echo "device tree differs from tron-dt.expect" >&2; exit 1; }

# Resource image (device tree and the stock logos, as the vendor's) and the FIT.
cd "$B"
cp /out/tron.dtb tron.dtb
gcc -O2 -o resource_tool "$L/scripts/resource_tool.c"
./resource_tool tron.dtb "$L/logo.bmp" "$L/logo_kernel.bmp" > /dev/null
cp "$L/arch/arm64/boot/Image" Image
cp /kernel/boot.its boot.its
mkimage -B 0x200 -E -p 0x800 -f boot.its /out/boot.itb > /dev/null
test "$(stat -c %s /out/boot.itb)" -lt $((256 * 1024 * 1024)) || { echo "boot.itb larger than the boot partition" >&2; exit 1; }

cp Image /out/Image
cp "$L/.config" /out/config
cp "$L/System.map" /out/System.map
tar --sort=name --mtime="@$EPOCH" --owner=0 --group=0 --numeric-owner -C modroot -cf /out/modules.tar lib
python3 - "$B/base.expanded" "$L/.config" > /out/config-diff.txt <<'EOF'
import sys
def load(path):
    d = {}
    for line in open(path):
        line = line.strip()
        if line.startswith('CONFIG_'):
            k, v = line.split('=', 1)
            d[k] = v
        elif line.startswith('# CONFIG_') and line.endswith(' is not set'):
            d[line[2:-11]] = 'n'
    return d
vendor, own = load(sys.argv[1]), load(sys.argv[2])
for k in sorted(set(vendor) | set(own)):
    a, b = vendor.get(k, 'n'), own.get(k, 'n')
    if a != b:
        print(f'{k} {a} -> {b}')
EOF
{
    echo "release $RELEASE"
    echo "source $SOURCE_URL $SOURCE_COMMIT"
    echo "compiler $GCC_NAME sha256 $GCC_SHA256"
    echo "vendor dtb sha256 $(sha256sum /vendor.dtb | cut -d' ' -f1)"
    echo "inputs sha256 $(cd /kernel && find . -type f ! -name '*.pyc' | sort | xargs sha256sum | sha256sum | cut -d' ' -f1)"
    echo "warnings $(grep -c 'warning:' "$B/warnings.txt" || true)"
    cd /out && sha256sum boot.itb Image tron.dtb modules.tar config
    dumpimage -l boot.itb
} > /out/build.txt
cat /out/build.txt
