#!/bin/bash
# Tests of the Tron kernel in qemu (arm64 virt, emulated): the build tree of build.sh plus test/qemu.config (the
# virtual hardware of qemu and the unit tests) becomes the test kernel; the root file system comes from
# testroot.Dockerfile and runs tron-test-init as PID 1. Nothing here runs on the Tron.
#   [TESTS="<test> ..."] run.sh <output dir of build.sh> <cache dir> <test dir> [cpus] [stress minutes]
# Each test leaves <test dir>/<test>.log; summary.txt lists PASS or FAIL per test, the exit code is 0 only if all pass.
# A test dir of an earlier run keeps its test kernels while the build and qemu.config stay the same (kernels.stamp);
# everything else runs again. TESTS picks some of the tests in qemu; the static checks always run.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
KERNEL=$(cd "$HERE/.." && pwd)

if [ "${1:-}" != --inside ]; then
    BUILD=$(realpath "${1:?output dir of build.sh}")
    CACHE=$(realpath "${2:?cache dir}")
    OUT=${3:?test dir}
    CPUS=${4:-2}
    STRESS=${5:-0}
    test -d "$BUILD/build/linux"
    mkdir -p "$OUT"
    OUT=$(realpath "$OUT")
    # Root file system: an arm64 image, exported and packed into ext4 by root in a throwaway container.
    tag=tron-kernel-testroot:$(sha256sum < "$HERE/testroot.Dockerfile" | cut -c1-12)
    docker image inspect "$tag" > /dev/null 2>&1 \
        || docker build -q --platform linux/arm64 -t "$tag" - < "$HERE/testroot.Dockerfile" > /dev/null
    cid=$(docker create --platform linux/arm64 "$tag")
    docker export "$cid" | docker run --rm -i --name "tron-kernel-root-$$" -v "$HERE:/test:ro" -v "$OUT:/out" \
        tron-kernel-build:2 sh -c '
        set -e
        mkdir /r && tar -x -C /r --exclude="dev/*"
        rm -f /out/root.img
        install -m 755 /test/tron-test-init /r/usr/local/sbin/tron-test-init
        mke2fs -q -t ext4 -L root -d /r /out/root.img 3G
        chown '"$(id -u):$(id -g)"' /out/root.img'
    docker rm "$cid" > /dev/null
    exec docker run --rm --name "tron-kernel-test-$$" --cpus "$CPUS" --memory 8g --user "$(id -u):$(id -g)" \
        -v "$KERNEL:/kernel:ro" -v "$BUILD:/build:ro" -v "$CACHE:/cache:ro" -v "$OUT:/out" \
        -e CPUS="$CPUS" -e STRESS="$STRESS" -e TESTS="${TESTS:-}" tron-kernel-build:2 /kernel/test/run.sh --inside
fi

# Inside the container from here on.
export ARCH=arm64 CROSS_COMPILE=$(echo /cache/gcc-arm-*/bin)/aarch64-none-linux-gnu-
export KBUILD_BUILD_TIMESTAMP="2024-06-26 06:57:16 UTC" KBUILD_BUILD_USER=mowbite KBUILD_BUILD_HOST=build
export LC_ALL=C TZ=UTC
cd /out

# Test kernels: the same tree and configuration plus qemu.config, built incrementally from a copy of the build; the
# same kernel without the rfkill fix, on which the rfkill test must fail.
stamp=$( (cat /build/Image /kernel/test/qemu.config; sed -n '/^diff --git/,$p' /kernel/patches/0001-*.patch) | sha256sum | cut -c1-64)
if [ "$(cat kernels.stamp 2>/dev/null)" != "$stamp" ]; then
    rm -rf linux-qemu Image Image-rfkill-unfixed kernels.stamp
    cp -a /build/build/linux linux-qemu
    cd linux-qemu
    scripts/kconfig/merge_config.sh -m -O . .config /kernel/test/qemu.config > /dev/null
    make -s olddefconfig
    while IFS= read -r line; do
        case "$line" in CONFIG_*) grep -qxF "$line" .config || { echo "test config not set: $line" >&2; exit 1; } ;; esac
    done < /kernel/test/qemu.config
    make -s -j"$CPUS" Image 2> /out/qemu-warnings.txt
    cp arch/arm64/boot/Image /out/Image
    git apply -R /kernel/patches/0001-*.patch
    make -s -j"$CPUS" Image 2>> /out/qemu-warnings.txt
    cp arch/arm64/boot/Image /out/Image-rfkill-unfixed
    git apply /kernel/patches/0001-*.patch
    cd /out
    echo "$stamp" > kernels.stamp
fi
cd linux-qemu

# Static checks of the own sources as they are now: checkpatch (style and common mistakes) and sparse.
cp -r /kernel/src/. .
OWN="drivers/media/i2c/metoak-stereo.h drivers/media/i2c/metoak-common.c drivers/media/i2c/metoak-power.c
     drivers/media/i2c/mosimor.c drivers/media/i2c/xc9080.c drivers/media/i2c/mosimor-test.c drivers/media/i2c/xc9080-test.c"
scripts/checkpatch.pl --strict --no-tree --terse --max-line-length=120 -f $OWN > /out/checkpatch.txt 2>&1 || true
scripts/checkpatch.pl --no-tree --no-signoff --terse /kernel/patches/*.patch >> /out/checkpatch.txt 2>&1 || true
touch drivers/media/i2c/metoak-*.c drivers/media/i2c/mosimor.c drivers/media/i2c/xc9080.c
make -s C=1 drivers/media/i2c/metoak-common.o drivers/media/i2c/metoak-power.o drivers/media/i2c/mosimor.o \
    drivers/media/i2c/xc9080.o > /out/sparse.txt 2>&1 || true
cd /out

# virt at EL2: PSCI goes through SMC, and the SMC calls of the Rockchip drivers to the secure firmware of the SoC
# (rockchip_drm_init among them) get "not supported" instead of an undefined instruction.
QEMU=(qemu-system-aarch64 -M virt,virtualization=on -cpu cortex-a76 -smp 2 -m 2048 -nographic -no-reboot
      -netdev user,id=n0 -device virtio-net-pci,netdev=n0,romfile= -device i6300esb -watchdog-action reset)
"${QEMU[@]}" -machine dumpdtb=virt.dtb > /dev/null 2>&1
cp virt.dtb virt-bt.dtb
fdtput -c virt-bt.dtb /wireless-bluetooth
fdtput -t s virt-bt.dtb /wireless-bluetooth compatible bluetooth-platdata
fdtput -t s virt-bt.dtb /wireless-bluetooth status okay
# The power node of the stereo module, its two lines on the GPIO controller of virt, and a regulator fed by the supply
# of the module: always on, it binds only once that is there.
cp virt.dtb virt-camera.dtb
gpio=$(fdtget -t x virt.dtb /pl061@9030000 phandle)
supply=0xcafe
fdtput -cp virt-camera.dtb /xc_power/camera-supply /camera-chip
fdtput -t s virt-camera.dtb /xc_power compatible xc_power
fdtput -t x virt-camera.dtb /xc_power fpga-gpios "$gpio" 0 0
fdtput -t x virt-camera.dtb /xc_power test-gpios "$gpio" 1 0
fdtput -t s virt-camera.dtb /xc_power/camera-supply compatible regulator-fixed
fdtput -t s virt-camera.dtb /xc_power/camera-supply regulator-name camera-module
fdtput -t x virt-camera.dtb /xc_power/camera-supply phandle $supply
fdtput -t s virt-camera.dtb /camera-chip compatible regulator-fixed
fdtput -t s virt-camera.dtb /camera-chip regulator-name camera-chip
fdtput virt-camera.dtb /camera-chip regulator-always-on
fdtput -t x virt-camera.dtb /camera-chip vin-supply $supply

# A small web server for the network tests (the guest reaches it as 10.0.2.2:8000).
mkdir -p www && echo tron-ok > www/ok
python3 -m http.server -d www 8000 > /dev/null 2>&1 &

# run <test> <image> <seconds> [extra qemu args]: boots, writes <test>.log, records the wall time to the end; fails
# for a test TESTS leaves out.
run() {
    local test=$1 image=$2 limit=$3
    shift 3
    [ -z "$TESTS" ] || [[ " $TESTS " == *" $test "* ]] || return 1
    local start=$SECONDS
    timeout "$limit" "${QEMU[@]}" -kernel "$image" -snapshot -drive file=root.img,if=virtio,format=raw \
        -append "console=ttyAMA0 root=/dev/vda rw rootwait init=/usr/local/sbin/tron-test-init tron.test=$test tron.minutes=$STRESS" \
        "$@" > "$test.log" 2>&1 || true
    echo $((SECONDS - start)) > "$test.time"
}

result() { echo "$1 $2" >> summary.txt; }

# Tests with PASS/FAIL lines from the guest.
judge() {
    local test=$1
    if grep -q "TRON-TEST: $test: END" "$test.log" && ! grep -q "TRON-TEST: $test: FAIL" "$test.log"; then
        result PASS "$test ($(grep -c "TRON-TEST: $test: PASS" "$test.log") checks, $(cat "$test.time") s)"
    else
        result FAIL "$test: $(grep -E "TRON-TEST: $test: FAIL|Kernel panic|Oops" "$test.log" | head -3 | tr '\n' ' ')"
    fi
}

# Tests that must end in a panic and a reboot: <test> <log pattern> [line before it, else the trigger of the guest].
judge_panic() {
    local test=$1 pattern=$2 before=${3:-TRON-TEST: $1: TRIGGERED}
    if grep -q "$before" "$test.log" && grep -qE "$pattern" "$test.log" &&
       grep -q "Kernel panic" "$test.log" && grep -qE "Rebooting in 10 seconds" "$test.log" &&
       ! grep -q "TRON-TEST: END" "$test.log"; then
        result PASS "$test (panic and reboot, $(cat "$test.time") s from boot)"
    else
        result FAIL "$test: $(grep -E "$before|TRON-TEST|panic|lockup|LOCKUP" "$test.log" | head -4 | tr '\n' ' ')"
    fi
}

: > summary.txt
if grep -q 'ERROR' checkpatch.txt; then result FAIL "checkpatch: $(grep -c ERROR checkpatch.txt) errors"; else
    result PASS "checkpatch ($(grep -c WARNING checkpatch.txt || true) warnings, see checkpatch.txt)"; fi
if grep -qE 'warning|error' sparse.txt; then result FAIL "sparse: $(grep -cE 'warning|error' sparse.txt) findings"; else
    result PASS "sparse on the own drivers"; fi
# The kernel without the rfkill fix runs the rfkill test of the guest and must oops on it.
judge_unfixed() {
    if grep -qE "Unable to handle kernel|Oops|Kernel panic" rfkill-unfixed.log && ! grep -q "TRON-TEST: rfkill: END" rfkill-unfixed.log; then
        result PASS "rfkill-unfixed (the unfixed kernel oopses, the test sees it)"
    else
        result FAIL "rfkill-unfixed: the unfixed kernel did not oops"
    fi
}

# A reset by the watchdog: the feeding stopped, the kernel said so, then the board went away without a panic or oops.
judge_reset() {
    if grep -q "TRON-TEST: watchdog-reset: TRIGGERED" watchdog-reset.log && grep -q "watchdog did not stop" watchdog-reset.log &&
       ! grep -qE "TRON-TEST: watchdog-reset: FAIL|TRON-TEST: END|Kernel panic|Oops|Internal error" watchdog-reset.log; then
        result PASS "watchdog-reset (reset after the feeding stopped, $(cat watchdog-reset.time) s from boot)"
    else
        result FAIL "watchdog-reset: $(grep -E "TRON-TEST|watchdog" watchdog-reset.log | head -4 | tr '\n' ' ')"
    fi
}

run boot Image 300 && judge boot
# Without its root file system the kernel restarts instead of waiting forever; qemu takes the last -append.
run no-root Image 200 -append "console=ttyAMA0 root=/dev/vdb rw rootwait=5" &&
    judge_panic no-root "VFS: Unable to mount root fs" "Waiting for root device /dev/vdb"
run camera Image 300 -dtb virt-camera.dtb && judge camera
run kunit Image 300 && judge kunit
run rfkill Image 300 -dtb virt-bt.dtb && judge rfkill
run rfkill-unfixed Image-rfkill-unfixed 300 -dtb virt-bt.dtb && judge_unfixed
run lkdtm-exception Image 300 && judge_panic lkdtm-exception "Internal error|Unable to handle"
run lkdtm-softlockup Image 400 && judge_panic lkdtm-softlockup "soft lockup"
run lkdtm-hardlockup Image 400 && judge_panic lkdtm-hardlockup "hard LOCKUP"
run lkdtm-warning Image 300 && judge lkdtm-warning
run lkdtm-hungtask Image 400 && judge lkdtm-hungtask
run watchdog-reset Image 400 && judge_reset
run net Image 600 && judge net
run docker Image 1500 && judge docker
if [ "$STRESS" -gt 0 ]; then
    run stress Image $((STRESS * 60 + 1200)) && judge stress
fi
cat summary.txt
! grep -q '^FAIL' summary.txt
