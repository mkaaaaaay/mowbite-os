# Root file system of the qemu tests (arm64): Docker, firewall and network tools, a load generator. run.sh adds
# tron-test-init as PID 1.
# arm64 image of debian:bookworm by digest, so the shared amd64 tag on the build host stays as it is.
FROM --platform=linux/arm64 debian:bookworm@sha256:4184f9eb21de4caff3f5437c44cabdd00732da98610ea65135159cba2d9d31dc
RUN apt-get update && apt-get install -y --no-install-recommends \
        busybox-static ca-certificates conntrack docker.io iproute2 iptables kmod nftables procps stress-ng \
        wireguard-tools \
    && rm -rf /var/lib/apt/lists/*
