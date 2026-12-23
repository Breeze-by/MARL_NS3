#!/usr/bin/env bash
# Build only a task-local Fast DDS. Never install over the ROS distribution.
set -euo pipefail
tools=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -P -- "$tools/../.." && pwd)
rootfs="$repo/../../base-01-econ/isolation/rootfs"
out="$repo/local-runs/tbfix21/dds"
mkdir -p "$out"
cd "$out"
if [[ -e libfastrtps.so.2.6.12 || -L libfastrtps.so.2.6.12 ]]; then
    echo "Refusing to overwrite the bound Fast DDS library in $out" >&2
    exit 1
fi

# Fast DDS tag v2.6.12 and the Jammy libasio-dev package. Verify external
# inputs before extraction, including cached downloads on a rebuild.
if [[ ! -f fastdds-2.6.12.tar.gz ]]; then
    curl -fsSL --output fastdds-2.6.12.tar.gz \
        https://codeload.github.com/eProsima/Fast-DDS/tar.gz/ac5c7b9014cd5b2bebf9c4b04dc229ca5a0a4338
fi
if [[ ! -f libasio-dev_1.18.1-1_all.deb ]]; then
    curl -fsSL --output libasio-dev_1.18.1-1_all.deb \
        https://archive.ubuntu.com/ubuntu/pool/universe/a/asio/libasio-dev_1.18.1-1_all.deb
fi
sha256sum -c <<'EOF'
017401b2e6749ca382418b08474423c6bf35b8cdc489c69a4aff3b9401231305  fastdds-2.6.12.tar.gz
765fe7bff62134db942c00953544f62f483cebc6ccf2b9153fb6fd40570e6b9c  libasio-dev_1.18.1-1_all.deb
EOF
mkdir -p src
tar -xzf fastdds-2.6.12.tar.gz --strip-components=1 -C src
dpkg-deb --extract libasio-dev_1.18.1-1_all.deb asio
patch -d src --batch --fuzz=0 -p1 < "$tools/dds_reader.patch"

# Match ROS Humble's Fast DDS security-enabled build. The solver, Fast CDR,
# OpenSSL and all other runtime dependencies stay in the original rootfs.
bwrap --die-with-parent --unshare-user --uid 0 --gid 0 --unshare-net --unshare-pid --unshare-ipc \
    --ro-bind "$rootfs" / --bind "$out" /mnt --tmpfs /tmp --dev /dev --proc /proc --chdir /mnt \
    /usr/bin/env -i PATH=/usr/bin:/bin HOME=/tmp LANG=C.UTF-8 CMAKE_PREFIX_PATH=/opt/ros/humble \
    LD_LIBRARY_PATH=/opt/ros/humble/lib /bin/bash -ec '
    cmake -S src -B build -DCMAKE_BUILD_TYPE=Release -DSECURITY=ON -DFASTDDS_STATISTICS=OFF \
        -DCOMPILE_TOOLS=OFF -DTHIRDPARTY=OFF -DAsio_INCLUDE_DIR=/mnt/asio/usr/include \
        -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG" -DCMAKE_SKIP_RPATH=ON
    cmake --build build --target fastrtps --parallel 8
    '
chmod 0444 build/src/cpp/libfastrtps.so.2.6.12
mv --no-clobber build/src/cpp/libfastrtps.so.2.6.12 libfastrtps.so.2.6.12
