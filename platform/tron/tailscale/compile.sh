#!/bin/bash
# Tailscale (github.com/tailscale/tailscale, BSD-3-Clause) for the mower from away, cross-built with the Go of the
# image it runs in (the version of its go.mod): one static program <dir>/tailscaled, tailscale is a link to it, the
# licenses of all it is made of in <dir>/licenses. Only what a connection needs is in it (health: its status knows
# whether the mower is online): the ready-made package takes files of other devices past the rules of the mower,
# updates itself when the account says so, and brings a shell and pages of its own. docker/os.Dockerfile runs it for the
# bundle.
#   compile.sh <new dir> [GOARCH, else arm64]
set -euo pipefail
DEST=${1:?new dir}
export GOARCH=${2:-arm64} GOOS=linux CGO_ENABLED=0 GOTOOLCHAIN=local GOFLAGS=-mod=readonly
VERSION=1.106.6
SHA256=cf9175a76c7167d0bd11d95b084cd896925ed04c48536df7031004345362e18d

test ! -e "$DEST" || { echo "$DEST exists" >&2; exit 1; }
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
curl -fsSL -o "$work/source.tar.gz" "https://github.com/tailscale/tailscale/archive/refs/tags/v$VERSION.tar.gz"
echo "$SHA256  $work/source.tar.gz" | sha256sum -c --quiet
tar -xzf "$work/source.tar.gz" -C "$work"
cd "$work/tailscale-$VERSION"
tags="ts_include_cli,$(GOOS='' GOARCH='' go run ./cmd/featuretags --min --add=osrouter,nattraversal,health)"
# What must not come back with a newer version.
for part in taildrop clientupdate ssh webclient peerapiserver netstack logtail; do
    case ",$tags," in
        *",ts_omit_$part,"*) ;;
        *) echo "$part would be in the build" >&2; exit 1 ;;
    esac
done
mkdir -p "$DEST/licenses"
go build -trimpath -tags "$tags" -o "$DEST/tailscaled" \
    -ldflags "-w -s -X tailscale.com/version.longStamp=$VERSION -X tailscale.com/version.shortStamp=$VERSION" \
    ./cmd/tailscaled
ln -s tailscaled "$DEST/tailscale"
cp "$(go env GOROOT)/LICENSE" "$DEST/licenses/go.txt"
# The license of every module, and of parts it took over with one of their own, beside a package of the build or above.
go list -deps -tags "$tags" -f '{{with .Module}}{{.Path}} {{.Dir}} {{end}}{{.Dir}}' ./cmd/tailscaled |
while read -r module root dir; do
    # A package of Go itself has no module.
    test -n "$dir" || continue
    until test "$dir" = "$root"; do echo "$module $root $dir"; dir=$(dirname "$dir"); done
    echo "$module $root $root"
done | sort -u |
while read -r module root dir; do
    found=$(find "$dir" -maxdepth 1 -type f ! -name '*.go' \( -iname 'LICEN[CS]E*' -o -iname 'COPYING*' \
                                               -o -iname 'NOTICE*' -o -iname 'PATENTS*' \) | sort)
    if test -z "$found"; then
        test "$dir" != "$root" || { echo "$module has no license" >&2; exit 1; }
        continue
    fi
    name=$module${dir#"$root"}
    while read -r file; do cp "$file" "$DEST/licenses/${name//\//_}-$(basename "$file")"; done <<< "$found"
done
chmod -R u+w "$DEST"
