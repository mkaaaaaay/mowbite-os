#!/bin/bash
# lpac (github.com/estkme-group/lpac, AGPL-3.0) for the eSIM of the Tron's modem: the source at COMMIT with the
# patches beside this script, built for arm64 in Ubuntu 24.04 like the base, without PC/SC, under
# /usr/lib/mowbite/lpac, with the cJSON fork that lpac pins (MIT). The tar holds the program, its libraries and
# drivers and, under share/source, the sources and the patches it was built from. Needs git, docker and the qemu-user
# binfmt handler for arm64.
#   build.sh <new .tar>
set -euo pipefail
OUT=${1:?new .tar}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=https://github.com/estkme-group/lpac.git
COMMIT=2b8cfbcd2cd1c42e6ca05997706bd7eabbebaf4d
IMAGE=ubuntu@sha256:fe81560990fae86dc4743202b2cb4d3df98d0bcf949173cecef15ce1127ef852
CJSON_REPO=https://github.com/CoelacanthusHex/cJSON.git
CJSON_COMMIT=4818f043bda624b5738384eae3a0189b2bd1f5e1
PREFIX=/usr/lib/mowbite/lpac

test ! -e "$OUT" || { echo "$OUT exists" >&2; exit 1; }
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

mkdir -p "$work/root$PREFIX/share/source"
# fetch <repo> <commit> <dir> <name>: the source at exactly that commit, and its tar.gz for share/source.
fetch() {
    git -C "$work" init -q "$3"
    git -C "$work/$3" fetch -q --depth 1 "$1" "$2"
    git -C "$work/$3" checkout -q FETCH_HEAD
    test "$(git -C "$work/$3" rev-parse HEAD)" = "$2" || { echo "fetched $4 is not $2" >&2; exit 1; }
    git -C "$work/$3" archive --prefix="$4-$2/" -o "$work/root$PREFIX/share/source/$4-$2.tar.gz" HEAD
}
fetch "$REPO" "$COMMIT" src lpac
fetch "$CJSON_REPO" "$CJSON_COMMIT" cjson cjson
cp "$HERE"/patches/*.patch "$work/root$PREFIX/share/source/"
for p in "$HERE"/patches/*.patch; do
    patch -s -p1 -d "$work/src" < "$p"
done
chmod -R a+rX "$work"

docker run --rm --platform linux/arm64 --network host -v "$work/src:/src:ro" -v "$work/cjson:/cjson:ro" -v "$work/root:/out" "$IMAGE" bash -c "
    set -e
    apt-get update -qq > /dev/null
    DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends cmake gcc make libc6-dev \
        libcurl4-openssl-dev pkg-config > /dev/null
    cmake -S /src -B /tmp/b -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX=$PREFIX \
        -DLPAC_WITH_APDU_PCSC=OFF -DLPAC_WITH_APDU_AT=ON -DFETCHCONTENT_SOURCE_DIR_CJSON=/cjson \
        -DFETCHCONTENT_FULLY_DISCONNECTED=ON > /dev/null
    cmake --build /tmp/b -j\$(nproc) > /dev/null
    DESTDIR=/out cmake --install /tmp/b > /dev/null
    rm -rf /out$PREFIX/include /out$PREFIX/lib/pkgconfig /out$PREFIX/lib/cmake /out$PREFIX/lib/*.a
    chown -R $(id -u):$(id -g) /out"
test -x "$work/root$PREFIX/bin/lpac" || { echo "no lpac built" >&2; exit 1; }
tar -C "$work/root" -cf "$OUT" --owner=0 --group=0 --numeric-owner --mode=go-w --sort=name ./usr
echo "lpac $COMMIT: $OUT, $(stat -c %s "$OUT") B"
