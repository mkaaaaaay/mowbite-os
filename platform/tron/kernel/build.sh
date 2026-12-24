#!/bin/bash
# Builds the MowBite kernel of the Tron: Rockchip's develop-6.12 source with the stable releases of kernel.org merged
# in (stable.py) and the patches and drivers beside this script; Rockchip's configuration for the RK3588 plus the
# vendor's changes (vendor.config) plus tron.config; the device tree tron.dts; the vendor's compiler. Runs in a
# throwaway container of the image from the Dockerfile beside it (tag tron-kernel-build:2).
#   build.sh <cache dir> <new output dir> [cpus]
# cache dir: compiler and source (about 3 GB), kept between builds.
# Output: boot.itb (FIT as the vendor's: fdt, kernel, resource), modules.tar, Image, tron.dtb, tron-dtb.dts (the
# compiled tree, decompiled), config, System.map, config-diff.txt (against Rockchip's plus the vendor's configuration),
# build.txt (inputs and sums).
set -euo pipefail

SOURCE_URL=https://github.com/rockchip-linux/kernel
# Head of develop-6.12 on 2026-12-22, unchanged since 2026-06-29.
SOURCE_COMMIT=470f9dccbdc42e7b8a824d0a5c5640a10e9457d2
# The stable release Rockchip's tree stands on, the one to merge, and the tree that comes out of it.
STABLE_URL=https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git
STABLE_BASE=ff2177382799753070b71747f646963147eabc7c # v6.12.69
STABLE_COMMIT=013075f5de70b3c9e3d12bd3fd15e18faad91552 # v6.12.123
MERGED_TREE=666cb3cb43ccdc60fd5d30bac559c2b7e6a96180
GCC_NAME=gcc-arm-10.3-2021.07-x86_64-aarch64-none-linux-gnu
GCC_URL=https://developer.arm.com/-/media/Files/downloads/gnu-a/10.3-2021.07/binrel/$GCC_NAME.tar.xz
GCC_SHA256=1e33d53dea59c8de823bbdfe0798280bdcd138636c7060da9d77a97ded095a84
# Raised for every build that goes to a mower: each build has its own release name, so the modules of the kernel on
# boot and of the one on trial in recovery lie side by side. The name ends in -mowbite, which the rootfs looks for.
# Never set back, also not for a new kernel version: mowbite-host orders kernels by this number (index serial).
BUILD=16
RELEASE=6.12.123-$BUILD-mowbite

HERE=$(cd "$(dirname "$0")" && pwd)

if [ "${1:-}" != --inside ]; then
    CACHE=$(realpath "${1:?cache dir}")
    OUT=${2:?new output dir}
    CPUS=${3:-2}
    test ! -e "$OUT" || { echo "$OUT exists" >&2; exit 1; }
    mkdir -p "$CACHE" "$OUT"
    OUT=$(realpath "$OUT")
    if [ ! -d "$CACHE/$GCC_NAME" ]; then
        tar=$CACHE/$GCC_NAME.tar.xz
        test -f "$tar" || curl -fsSL -o "$tar" "$GCC_URL"
        echo "$GCC_SHA256  $tar" | sha256sum -c --quiet
        tar -xJf "$tar" -C "$CACHE"
    fi
    test -d "$CACHE/linux.git" || git init -q --bare "$CACHE/linux.git"
    # fetch <url> <commit>: into the cache unless it is there; its ref lets the next one come as a difference.
    fetch() {
        git -C "$CACHE/linux.git" cat-file -e "$2^{commit}" 2>/dev/null ||
            git -C "$CACHE/linux.git" fetch -q --depth 1 "$1" "$2:refs/heads/pin-${2::12}"
    }
    fetch "$SOURCE_URL" "$SOURCE_COMMIT"
    fetch "$SOURCE_URL" "$STABLE_BASE" # kernel.org does not know Rockchip's commit and would send all of it
    fetch "$STABLE_URL" "$STABLE_COMMIT"
    exec docker run --rm --name "tron-kernel-$$" --cpus "$CPUS" --memory 6g --user "$(id -u):$(id -g)" \
        -v "$HERE:/kernel:ro" -v "$CACHE:/cache:ro" -v "$OUT:/out" \
        -e CPUS="$CPUS" tron-kernel-build:2 /kernel/build.sh --inside
fi

# Inside the container from here on.
export ARCH=arm64 CROSS_COMPILE=/cache/$GCC_NAME/bin/aarch64-none-linux-gnu-
# Fixed build stamps (the time of the stable release), so the same inputs give the same files.
EPOCH=$(git -C /cache/linux.git show -s --format=%ct "$STABLE_COMMIT")
export KBUILD_BUILD_TIMESTAMP="$(date -ud "@$EPOCH" '+%F %T UTC')" KBUILD_BUILD_USER=mowbite KBUILD_BUILD_HOST=build
export KBUILD_BUILD_VERSION=1 SOURCE_DATE_EPOCH=$EPOCH LC_ALL=C TZ=UTC
B=/out/build
L=$B/linux
mkdir -p "$L"

# The merged source: new objects beside the cache, which stays as it is.
mkdir "$B/objects"
merged() {
    GIT_DIR=/cache/linux.git GIT_OBJECT_DIRECTORY=$B/objects GIT_ALTERNATE_OBJECT_DIRECTORIES=/cache/linux.git/objects \
        GIT_INDEX_FILE=$B/index "$@"
}
tree=$(merged python3 /kernel/stable.py "$STABLE_BASE" "$SOURCE_COMMIT" "$STABLE_COMMIT")
test "$tree" = "$MERGED_TREE" || { echo "the merge gave the tree $tree" >&2; exit 1; }
merged git archive "$tree" | tar -x -C "$L"
rm -rf "$B/objects" "$B/index"
cd "$L"

# Own drivers, then the patches in order; git apply takes no fuzz, any mismatch stops the build.
cp -r /kernel/src/. .
shopt -s nullglob
for p in /kernel/patches/*.patch; do
    git apply "$p" || { echo "patch failed: ${p##*/}" >&2; exit 1; }
done

# merge <fragment>: puts it on .config; every line of it must hold afterwards.
merge() {
    local line opt bad=0
    scripts/kconfig/merge_config.sh -m -O . .config "$1" > /dev/null
    make -s olddefconfig
    while IFS= read -r line; do
        case "$line" in
        CONFIG_*) grep -qxF "$line" .config || { echo "not set as wanted: $line (${1##*/})" >&2; bad=1; } ;;
        "# CONFIG_"*" is not set")
            opt=${line#\# }
            opt=${opt%% *}
            ! grep -q "^$opt=" .config || { echo "not off: $opt (${1##*/})" >&2; bad=1; } ;;
        esac
    done < "$1"
    return $bad
}
# Rockchip's configuration for the RK3588 and the vendor's changes to it, then tron.config.
make -s rockchip_linux_defconfig rk3588.config
merge /kernel/vendor.config
cp .config "$B/base.expanded"
merge /kernel/tron.config

# Before the long part what fails fast: the device tree from tron.dts beside Rockchip's trees, with symbols as the
# vendor's, and the release name.
D=arch/arm64/boot/dts/rockchip
cp /kernel/tron.dts "$D/tron.dts"
printf 'dtb-y += tron.dtb\nDTC_FLAGS_tron := -@\n' >> "$D/Makefile"
make -s EXTRAVERSION=-$BUILD rockchip/tron.dtb 2> "$B/dt-warnings.txt"
cp "$D/tron.dtb" /out/tron.dtb
dtc -q -s -I dtb -O dts /out/tron.dtb > /out/tron-dtb.dts
python3 /kernel/pinclash.py /out/tron-dtb.dts || { echo "pins muxed and used as GPIO by different devices" >&2; exit 1; }
release=$(cat include/config/kernel.release)
test "$release" = "$RELEASE" || { echo "the release is $release, not $RELEASE" >&2; exit 1; }

make -s -j"$CPUS" EXTRAVERSION=-$BUILD Image modules 2> "$B/warnings.txt"
make -s -j"$CPUS" EXTRAVERSION=-$BUILD INSTALL_MOD_PATH="$B/modroot" INSTALL_MOD_STRIP=1 modules_install
rm -f "$B/modroot/lib/modules/$RELEASE/build" "$B/modroot/lib/modules/$RELEASE/source"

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
    echo "stable $STABLE_URL $STABLE_COMMIT, merged tree $MERGED_TREE"
    echo "compiler $GCC_NAME sha256 $GCC_SHA256"
    echo "inputs sha256 $(cd /kernel && find . -type f ! -name '*.pyc' | sort | xargs sha256sum | sha256sum | cut -d' ' -f1)"
    echo "warnings $(grep -c 'warning:' "$B/warnings.txt" || true)," \
        "outside bcmdhd $(grep 'warning:' "$B/warnings.txt" | grep -vc '/rkwifi/bcmdhd/' || true)," \
        "device tree $(grep -c 'arning' "$B/dt-warnings.txt" || true)"
    cd /out && sha256sum boot.itb Image tron.dtb modules.tar config
    dumpimage -l boot.itb
} > /out/build.txt
cat /out/build.txt
