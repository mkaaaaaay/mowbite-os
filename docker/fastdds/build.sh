#!/bin/bash
# build.sh <out dir>: libfastrtps of Fast DDS as the ROS package builds it, with clock-step.patch, stripped, with its
# licence and the patch beside it. Without the patch a reader with several writers can hang on an old message after the
# system clock steps back, lose the newest one or get the messages of a writer out of order.
set -euo pipefail
out=$1
version=2.14.8
commit=5fb7937d09c11a171db57a14dce0744f110a95c8  # release/jazzy/fastrtps/2.14.8-1
here=$(dirname "$(readlink -f "$0")")
lib=libfastrtps.so.${version%.*}

ros=/opt/ros/${ROS_DISTRO:?}
if [ ! -e "$ros/lib/$lib" ]; then
    echo "$ros has no $lib: docker/fastdds needs the version this ROS links" >&2
    exit 1
fi
src=$(mktemp -d)
trap 'rm -rf "$src"' EXIT
cd "$src"
git init -q .
git fetch -q --depth 1 https://github.com/ros2-gbp/fastdds-release.git "$commit"
git checkout -q FETCH_HEAD
git apply "$here/clock-step.patch"

# The flags and options of debian/rules of that release.
export DEB_CXXFLAGS_MAINT_APPEND=-DNDEBUG
eval "$(dpkg-buildflags --export=sh)"
export LDFLAGS=
cmake -S . -B build -DCMAKE_BUILD_TYPE=None -DCMAKE_PREFIX_PATH="$ros" -DINSTALL_EXAMPLES=OFF -DSECURITY=ON \
    -DAPPEND_PROJECT_NAME_TO_INCLUDEDIR=ON -DBUILD_TESTING=OFF > cmake.log || { tail -30 cmake.log; exit 1; }
cmake --build build -j"${BUILD_JOBS:-$(nproc)}" --target fastrtps > build.log 2>&1 || { tail -40 build.log; exit 1; }

built=build/src/cpp/libfastrtps.so.$version
symbols() { nm -D --defined-only "$1" | awk '{ print $3 }' | sort -u; }
missing=$(comm -23 <(symbols "$ros/lib/$lib") <(symbols "$built"))
if [ -n "$missing" ]; then
    echo "$built lacks symbols of $ros/lib/$lib:" >&2
    head -20 <<< "$missing" >&2
    exit 1
fi
mkdir -p "$out/lib"
strip --strip-unneeded -o "$out/lib/$lib" "$built"
cp LICENSE "$here/clock-step.patch" "$out/"
