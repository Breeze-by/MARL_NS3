#!/usr/bin/env bash
# Rebuild the Jammy transport DSO only, against its original installed headers.
set -euo pipefail
tools=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -P -- "$tools/../.." && pwd)
rootfs="$repo/../../base-01-econ/isolation/rootfs"
out="$repo/local-runs/tbfix21/gazebo"
mkdir -p "$out"
cd "$out"
lib=libgazebo_transport.so.11.10.2
if [[ -e $lib || -L $lib ]]; then
    echo "Refusing to overwrite the bound Gazebo transport in $out" >&2
    exit 1
fi

# Ubuntu gazebo_11.10.2+dfsg-1.dsc. No Debian patch affects these sources.
archive=gazebo_11.10.2+dfsg.orig.tar.xz
if [[ ! -f $archive ]]; then
    curl -fsSL --output "$archive" "https://archive.ubuntu.com/ubuntu/pool/universe/g/gazebo/$archive"
fi
echo "4f90e170117ed58f269ed2c30089b23f9b8a41ce0c80e783656b0843d518ee1c  $archive" | sha256sum -c -
mkdir -p src build
tar -xJf "$archive" --strip-components=1 -C src gazebo-gazebo11_11.10.2/gazebo/transport
patch -d src --batch --fuzz=0 -p1 < "$tools/gazebo_transport.patch"

bwrap --die-with-parent --unshare-user --uid 0 --gid 0 --unshare-net --unshare-pid --unshare-ipc \
    --ro-bind "$rootfs" / --bind "$out" /mnt --tmpfs /tmp --dev /dev --proc /proc --chdir /mnt/build \
    /usr/bin/env -i PATH=/usr/bin:/bin HOME=/tmp LANG=C.UTF-8 /bin/bash -e <<'BUILD'
test "$(dpkg-query -W -f='${Version}' libgazebo-dev)" = 11.10.2+dfsg-1
src=/mnt/src/gazebo/transport
flags=$(pkg-config --cflags gazebo)
# Reuse the exact source list and default master URI from Gazebo 11.10.2.
sources=$(sed -n '/^set (sources$/,/^)/s/^  \([^ ]*\.cc\)$/\1/p' "$src/CMakeLists.txt")
printf '%s\n' $sources | xargs -P8 -I@ g++ $flags -O2 -DNDEBUG -fPIC \
    -fvisibility=hidden -fvisibility-inlines-hidden -DBUILDING_DLL_GZ_TRANSPORT \
    '-DGAZEBO_DEFAULT_MASTER_HOST="localhost"' -DGAZEBO_DEFAULT_MASTER_PORT=11345 -c "$src/@"
g++ -shared -Wl,-z,defs -Wl,-soname,libgazebo_transport.so.11 -o libgazebo_transport.so.11.10.2 \
    ${sources//.cc/.o} -lgazebo_msgs -ltbb -lgazebo_common -lboost_thread -lprotobuf -lignition-msgs5
BUILD
chmod 0444 "build/$lib"
mv --no-clobber "build/$lib" "$lib"
