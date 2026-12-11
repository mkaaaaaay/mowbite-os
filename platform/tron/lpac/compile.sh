#!/bin/bash
# lpac (github.com/estkme-group/lpac, AGPL-3.0) for the eSIM of the Tron's modem, in Ubuntu 24.04 of the target
# architecture as root: the source at COMMIT with the cJSON fork it pins (MIT) and the patches beside this script,
# without PC/SC, relocatable into <dir> (bin/lpac and its drivers in bin/driver, libraries in lib, found through
# RUNPATH $ORIGIN), the sources and patches under share/source. build.sh runs it for the base, docker/os.Dockerfile for
# the bundle.
#   compile.sh <new dir>
set -euo pipefail
DEST=${1:?new dir}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=https://github.com/estkme-group/lpac.git
COMMIT=2b8cfbcd2cd1c42e6ca05997706bd7eabbebaf4d
CJSON_REPO=https://github.com/CoelacanthusHex/cJSON.git
CJSON_COMMIT=4818f043bda624b5738384eae3a0189b2bd1f5e1

test ! -e "$DEST" || { echo "$DEST exists" >&2; exit 1; }
apt-get update -qq > /dev/null
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends ca-certificates git patch cmake gcc make \
    libc6-dev libcurl4-openssl-dev pkg-config > /dev/null
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir -p "$DEST/share/source"
# fetch <repo> <commit> <name>: the source at exactly that commit in $work/<name>, its tar.gz in share/source.
fetch() {
    git init -q "$work/$3"
    git -C "$work/$3" fetch -q --depth 1 "$1" "$2"
    git -C "$work/$3" checkout -q FETCH_HEAD
    test "$(git -C "$work/$3" rev-parse HEAD)" = "$2" || { echo "fetched $3 is not $2" >&2; exit 1; }
    git -C "$work/$3" archive --prefix="$3-$2/" -o "$DEST/share/source/$3-$2.tar.gz" HEAD
}
fetch "$REPO" "$COMMIT" lpac
fetch "$CJSON_REPO" "$CJSON_COMMIT" cjson
cp "$HERE"/patches/*.patch "$DEST/share/source/"
for p in "$HERE"/patches/*.patch; do
    patch -s -p1 -d "$work/lpac" < "$p"
done
# The driver loader looks in driver/ beside the program when the first RUNPATH entry is $ORIGIN.
cmake -S "$work/lpac" -B "$work/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX="$DEST" \
    "-DCMAKE_INSTALL_RPATH=\$ORIGIN;\$ORIGIN/../lib;\$ORIGIN/../../lib" -DDRIVER_INSTALL_PATH=bin/driver \
    -DLPAC_WITH_APDU_PCSC=OFF -DLPAC_WITH_APDU_AT=ON -DFETCHCONTENT_SOURCE_DIR_CJSON="$work/cjson" \
    -DFETCHCONTENT_FULLY_DISCONNECTED=ON > /dev/null
cmake --build "$work/build" -j"$(nproc)" > /dev/null
cmake --install "$work/build" > /dev/null
rm -rf "$DEST/include" "$DEST/lib/pkgconfig" "$DEST/lib/cmake" "$DEST"/lib/*.a
"$DEST/bin/lpac" version | grep -q '"code":0' || { echo "lpac does not run from $DEST" >&2; exit 1; }
