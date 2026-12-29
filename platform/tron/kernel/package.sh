#!/bin/bash
# The kernel package for the installer from an output folder of build.sh: <out dir>/mowbite-kernel-<release>.tar.gz
# with kernel.json, boot.itb and modules.tar. kernel.json names the release, size and sha256 of both files, the hash of
# the build inputs and, from approved.json beside this script, the U-Boot partitions and vendor device trees the kernel
# was tried on: the installer offers it only to a Tron whose saved uboot and boot match them, and kernel-write of the
# rootfs writes it on the mower only when they match. It is no bundle of mowbite-host. Unsigned; sign it with
#   ssh-keygen -Y sign -f <private key> -n mowbite-kernel <package>
# The source archive of the build comes along: it goes into the same release as the package (GPL-2.0).
#   package.sh <output dir of build.sh> <out dir>
set -euo pipefail
if [ $# -ne 2 ]; then
    echo "usage: $0 <output dir of build.sh> <out dir>" >&2
    exit 2
fi
build=$(realpath "$1")
out=$(realpath "$2")
here=$(dirname "$(readlink -f "$0")")
release=$(awk '$1 == "release" {print $2}' "$build/build.txt")
inputs=$(awk '$1 == "inputs" {print $3}' "$build/build.txt")
[[ $release =~ ^[0-9.]+-[0-9]+-mowbite$ ]] || { echo "release '$release' has no build number" >&2; exit 1; }
source=mowbite-kernel-$release-source.tar.xz
for f in boot.itb modules.tar "$source"; do
    want=$(awk -v f="$f" '$2 == f {print $1}' "$build/build.txt")
    [ "$(sha256sum < "$build/$f" | cut -d' ' -f1)" = "$want" ] || { echo "$f differs from build.txt" >&2; exit 1; }
done
tar -tf "$build/modules.tar" | grep -v -e '^lib/$' -e '^lib/modules/$' -e "^lib/modules/$release/" && {
    echo "modules.tar holds more than lib/modules/$release" >&2
    exit 1
}
package=$out/mowbite-kernel-$release.tar.gz
test ! -e "$package" || { echo "$package exists" >&2; exit 1; }
work=$(mktemp -d "$out/.kernel.XXXXXX")
trap 'rm -rf "$work"' EXIT
cp "$build/boot.itb" "$build/modules.tar" "$work/"
python3 -I - "$work" "$release" "$inputs" "$here/approved.json" > "$work/kernel.json" <<'PY'
import hashlib, json, os, sys
work, release, inputs, approved = sys.argv[1:]
def entry(name):
    path = os.path.join(work, name)
    with open(path, "rb") as f:
        return {"size": os.path.getsize(path), "sha256": hashlib.sha256(f.read()).hexdigest()}
allowed = json.load(open(approved))
assert set(allowed) == {"uboot", "fdt"} and all(allowed.values()), "approved.json needs uboot and fdt"
print(json.dumps({"schema": 1, "platform": "tron", "release": release, "inputs": inputs,
                  "boot_itb": entry("boot.itb"), "modules_tar": entry("modules.tar"), "approved": allowed},
                 indent=1, sort_keys=True))
PY
tar -C "$work" --owner=0 --group=0 --numeric-owner --sort=name --mtime=@0 --mode=a+r,go-w -czf "$package.tmp" \
    kernel.json boot.itb modules.tar
[ "$build" = "$out" ] || cp "$build/$source" "$out/"
mv "$package.tmp" "$package"
echo "$package $(($(stat -c %s "$package") / 1000000)) MB sha256 $(sha256sum "$package" | cut -d' ' -f1)"
echo "with its source $out/$source"
