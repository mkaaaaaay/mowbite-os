#!/bin/bash
# The encrypted door (main.go), checked, tested and built with the Go of the image it runs in: one static program
# <dir>/mowbite-door and the license of Go beside it. docker/os.Dockerfile runs it for the bundle.
#   compile.sh <new dir> [GOARCH, else arm64]
set -euo pipefail
DEST=${1:?new dir}
export CGO_ENABLED=0 GOTOOLCHAIN=local GOFLAGS="-mod=readonly -buildvcs=false"
test ! -e "$DEST" || { echo "$DEST exists" >&2; exit 1; }
cd "$(dirname "$(readlink -f "$0")")"
unformatted=$(gofmt -l .)
test -z "$unformatted" || { echo "gofmt: $unformatted" >&2; exit 1; }
go vet .
go test .
mkdir -p "$DEST"
GOOS=linux GOARCH=${2:-arm64} go build -trimpath -ldflags "-w -s" -o "$DEST/mowbite-door" .
cp "$(go env GOROOT)/LICENSE" "$DEST/go-license.txt"
