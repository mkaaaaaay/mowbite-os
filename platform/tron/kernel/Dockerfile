# Build and test environment of the Tron kernel; the cross compiler comes from build.sh (pinned Arm release).
FROM debian:bookworm
RUN apt-get update && apt-get install -y --no-install-recommends \
        bc bison ca-certificates cpio device-tree-compiler file flex gcc git kmod libc6-dev libelf-dev libssl-dev \
        make perl python3 rsync u-boot-tools xz-utils zstd \
        qemu-system-arm busybox-static \
    && rm -rf /var/lib/apt/lists/*
# The Rockchip tree runs scripts/gcc-wrapper.py as "python"; sparse for the static check of the own drivers.
RUN apt-get update && apt-get install -y --no-install-recommends python-is-python3 sparse \
    && rm -rf /var/lib/apt/lists/*
