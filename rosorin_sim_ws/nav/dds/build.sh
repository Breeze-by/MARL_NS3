#!/bin/bash
# Recompile one source with the project's original Fast DDS build flags and
# relink its existing object files. Both the baseline and ROS stay read-only.
set -euo pipefail
cd "$(dirname "$0")"
source ../../host_paths.sh
dds="$repo/local-runs/tbfix21/dds"
dest="$repo/local-runs/rosorindds1"
mkdir -p "$dest"
out=libfastrtps.so.2.6.12
test ! -e "$dest/$out" || { echo "Refusing to overwrite $out" >&2; exit 1; }
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
patch --batch --fuzz=0 -o "$tmp/SecurityManager.cpp" "$dds/src/src/cpp/rtps/security/SecurityManager.cpp" < endpoint.patch
bwrap --unshare-user --uid 0 --gid 0 --unshare-net --unshare-pid --unshare-ipc --die-with-parent \
    --ro-bind "$base/isolation/rootfs" / --ro-bind "$dds" /mnt --bind "$tmp" /media \
    --tmpfs /tmp --dev /dev --proc /proc --chdir /mnt/build/src/cpp \
    /usr/bin/env -i PATH=/usr/bin:/bin HOME=/tmp LANG=C.UTF-8 LD_LIBRARY_PATH=/opt/ros/humble/lib /bin/bash -ec '
    cfg=CMakeFiles/fastrtps.dir
    make -f "$cfg/flags.make" -f - << "MAKE"
build:
	/usr/bin/c++ $(CXX_DEFINES) $(CXX_INCLUDES) $(CXX_FLAGS) -I/mnt/src/src/cpp/rtps/security -c /media/SecurityManager.cpp -o /media/SecurityManager.cpp.o
MAKE
    sed -e "s|$cfg/rtps/security/SecurityManager.cpp.o |/media/SecurityManager.cpp.o |" \
        -e "s|-o libfastrtps.so|-o /media/libfastrtps.so|" "$cfg/link.txt" > /tmp/link
    grep -q /media/SecurityManager.cpp.o /tmp/link
    bash -e /tmp/link'
install -m 444 "$tmp/$out" "$dest/$out"
install -m 444 build.sh endpoint.patch "$dest/"
