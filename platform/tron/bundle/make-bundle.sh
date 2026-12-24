#!/bin/bash
# A bundle of MowBite OS for mowbite-host on the Tron from an arm64 image of docker/os.Dockerfile (a loaded image or
# the .tar of docker save): <out dir>/mowbite-os-<revision>.tar.gz with <revision>/install, planner, app (when the
# image has one, readable for mowbite-web), tools (the safety measurement for mowbite-measure), lpac (for the eSIM,
# with its sources), tailscale (for the mower from away, with the licenses), door (the encrypted door), revision,
# LICENSE (of this repo at the commit; planner and app keep their own) and bundle.json (format 2). serial is the commit
# time of the image's commit and base the rootfs version it needs, both read from this repo at that commit; from the
# image api and api_break (its schema), planner_files_version (data_schema.json of mowbite_bridge), planner_interface
# (contract.json of its planner, none without one) and bundled, what it brings of planner and app; platforms, the
# mowers it is for, from PLATFORMS (names separated by spaces, tron without it).
# Unsigned; the owner signs it with sign-bundle.sh.
set -euo pipefail
platforms=${PLATFORMS:-tron}
if [ $# -ne 2 ]; then
    echo "usage: $0 <image or image.tar> <out dir>" >&2
    exit 2
fi
image=$1
out=$2
if [ -f "$image" ]; then
    image=$(docker load -i "$image" | sed -n 's/^Loaded image: //p' | tail -1)
fi
label() { docker image inspect -f "{{ index .Config.Labels \"$1\" }}" "$image"; }
arch=$(docker image inspect -f '{{ .Architecture }}' "$image")
commit=$(label org.opencontainers.image.revision)
min_app=$(label mowbite.min_app)
if [ "$arch" != arm64 ] || ! [[ $commit =~ ^[0-9a-f]{40}$ ]] || [ -z "$min_app" ]; then
    echo "$image: architecture '$arch', revision '$commit', min_app '$min_app'; needs arm64, a commit and min_app" >&2
    exit 1
fi
revision=${commit:0:12}
here=$(dirname "$(readlink -f "$0")")
if ! serial=$(git -C "$here" show -s --format=%ct "$commit" 2> /dev/null) ||
   ! base=$(git -C "$here" show "$commit:platform/tron/rootfs/files/usr/lib/mowbite/base" 2> /dev/null) ||
   ! base_packages=$(git -C "$here" show "$commit:platform/tron/rootfs/base-packages.txt" 2> /dev/null); then
    echo "commit $commit, its usr/lib/mowbite/base or base-packages.txt is not in the repo at $here: fetch it first" >&2
    exit 1
fi
source "$here/pack.sh"
work=$(mktemp -d "$out/.bundle.XXXXXX")
container=
cleanup() {
    [ -z "$container" ] || docker rm "$container" > /dev/null
    rm -rf "$work"
}
trap cleanup EXIT
container=$(docker create --platform linux/arm64 "$image" true)
mkdir "$work/$revision"
docker cp -q "$container:/ws/install" "$work/$revision/install"
docker cp -q "$container:/opt/mowbite_planner" "$work/$revision/planner"
docker cp -q "$container:/opt/mowbite_app" "$work/app"
if [ -f "$work/app/app.json" ]; then
    mv "$work/app" "$work/$revision/app"
fi
docker cp -q "$container:/ws/tools" "$work/$revision/tools"
docker cp -q "$container:/opt/lpac" "$work/$revision/lpac"
test -x "$work/$revision/lpac/bin/lpac" || { echo "$image has no lpac in /opt/lpac" >&2; exit 1; }
docker cp -q "$container:/opt/tailscale" "$work/$revision/tailscale"
test -x "$work/$revision/tailscale/tailscaled" || { echo "$image has no tailscaled in /opt/tailscale" >&2; exit 1; }
docker cp -q "$container:/opt/door" "$work/$revision/door"
test -x "$work/$revision/door/mowbite-door" || { echo "$image has no mowbite-door in /opt/door" >&2; exit 1; }
docker cp -q "$container:/opt/runtime-packages.txt" "$work/runtime-packages.txt"
printf '%s\n' "$base_packages" > "$work/base-packages.txt"
printf '%s\n' "$commit" > "$work/$revision/revision"
git -C "$here" show "$commit:LICENSE" > "$work/$revision/LICENSE"
fields=$(python3 -I - "$HOST_LIB" "$work" "$revision" "$commit" "$min_app" "$serial" "$base" "$platforms" \
         "$here/../rootfs" <<'PY'
import glob, json, os, sys
host, work, revision, commit, min_app, serial, base, platforms, rootfs = sys.argv[1:]
sys.path.insert(0, os.path.join(host, "bundle"))
sys.path.insert(0, rootfs)
import app_export, base_packages, planner_meta
tree = f"{work}/{revision}"
# Every platform the bundle names has its package in the image, under its name in the ament index.
for name in platforms.split():
    if not glob.glob(f"{tree}/install/*/share/ament_index/resource_index/mowbite_platform/{name}"):
        sys.exit(f"the image has no platform {name}")
# lame encodes the sounds for the speaker of an xCore board (output hw); the Tron plays through alsa.
not_on_tron = {"lame"}
packages = sorted({line.strip() for line in open(f"{work}/runtime-packages.txt") if line.strip()} - not_on_tron)
# A fresh rootfs of this base has to run the bundle; the host checks the packages again before installing.
with open(f"{work}/base-packages.txt") as f:
    lacking = base_packages.missing(packages, f.read(), base.strip())
if lacking:
    sys.exit(f"base {base.strip()} lacks runtime packages {' '.join(lacking)}: add them to packages.txt, build a base")
with open(f"{tree}/install/mowbite_api/share/mowbite_api/api.schema.json") as f:
    schema = json.load(f)
with open(f"{tree}/install/mowbite_bridge/share/mowbite_bridge/data_schema.json") as f:
    table = json.load(f)
meta = {"commit": commit, "serial": int(serial), "base": int(base.strip()), "platforms": platforms.split(),
        "api": schema["x-api"], "api_break": schema["x-api-break"], "min_app": min_app,
        "runtime_packages": packages,
        "planner_files_version": table["planner_files_version"][str(table["schema"])]}
planner = planner_meta.read(f"{tree}/planner")
if "interface" in planner:
    meta["planner_interface"] = planner["interface"]
with open(f"{tree}/planner/source.json") as f:
    source = json.load(f)
meta["bundled"] = {"planner": {"revision": source["commit"][:12], "version": planner["version"],
                               "serial": source["serial"]}}
if os.path.isdir(f"{tree}/app"):
    app = app_export.meta(f"{tree}/app")
    meta["bundled"]["app"] = {"revision": app["commit"][:12], "version": app["version"], "serial": app["serial"]}
print(json.dumps(meta))
PY
)
bundle_json os "$fields" > "$work/$revision/bundle.json"
pack "$work/$revision" "$out"
