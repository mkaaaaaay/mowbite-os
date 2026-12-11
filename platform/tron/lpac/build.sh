#!/bin/bash
# lpac for the base: compile.sh in Ubuntu 24.04 arm64 like the base, into /usr/lib/mowbite/lpac of a tar owned by
# root. mowbite-host prefers the lpac of the running OS bundle and falls back to this one. Needs docker and the
# qemu-user binfmt handler for arm64.
#   build.sh <new .tar>
set -euo pipefail
OUT=${1:?new .tar}
HERE=$(cd "$(dirname "$0")" && pwd)
IMAGE=ubuntu@sha256:fe81560990fae86dc4743202b2cb4d3df98d0bcf949173cecef15ce1127ef852
PREFIX=/usr/lib/mowbite/lpac

test ! -e "$OUT" || { echo "$OUT exists" >&2; exit 1; }
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
chmod 755 "$work"
docker run --rm --platform linux/arm64 --network host -v "$HERE:/lpac:ro" -v "$work:/out" "$IMAGE" \
    bash -c "/lpac/compile.sh /out/root$PREFIX; rc=\$?; chown -R $(id -u):$(id -g) /out; exit \$rc"
tar -C "$work/root" -cf "$OUT" --owner=0 --group=0 --numeric-owner --mode=go-w --sort=name ./usr
echo "lpac: $OUT, $(stat -c %s "$OUT") B"
