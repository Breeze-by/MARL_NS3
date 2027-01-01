#!/bin/bash
# No access to the live ROS graph, physical hardware or existing runs' outputs.
set -eu
cd "$(dirname "$0")"
source ../host_paths.sh
mounts=()
args=()
if [[ ${1:-} == fixed ]]; then
    derived=$(mktemp -d)
    trap 'rm -f "$derived/observe.py"; rmdir "$derived"' EXIT
    PYTHONPATH="$ws:$repo" /usr/bin/python3 -B -c 'from recorder import derive; from pathlib import Path; import sys; derive(Path(sys.argv[1]))' "$derived/observe.py"
    mounts+=(--ro-bind "$derived/observe.py" /mnt/tools/exp02/observe.py
             --ro-bind "$repo/local-runs/tbfix21/dds/libfastrtps.so.2.6.12" /opt/ros/humble/lib/libfastrtps.so.2.6.12)
fi
if [[ -n "${MEMCHECK_DIR:-}" ]]; then
    mounts+=(--tmpfs /usr/lib)
    for dir in "$base"/isolation/rootfs/usr/lib/*; do mounts+=(--ro-bind "$dir" "/usr/lib/${dir##*/}"); done
    mounts+=(--ro-bind "$MEMCHECK_DIR/vg" /tmp/vg --ro-bind "$MEMCHECK_DIR/dbg/usr/lib/debug" /usr/lib/debug)
    args=(/tmp/vg/usr/bin/valgrind --error-exitcode=96 --suppressions=/media/perf/loader.supp --num-callers=28 --leak-check=full --show-leak-kinds=definite --errors-for-leak-kinds=none --undef-value-errors=no)
fi
bwrap --die-with-parent --unshare-user --uid 0 --gid 0 --unshare-net --unshare-pid --unshare-ipc \
    --ro-bind "$base/isolation/rootfs" / --tmpfs /tmp --tmpfs /root --dev /dev --proc /proc \
    --ro-bind /sys /sys --ro-bind "$base" /project --ro-bind "$repo" /mnt --ro-bind "$ws" /media \
    "${mounts[@]}" --chdir /mnt /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root LANG=C.UTF-8 \
    VALGRIND_LIB=/tmp/vg/usr/libexec/valgrind ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 /bin/bash -ec '
    source /opt/ros/humble/setup.bash
    source /project/workspace/install/setup.bash
    export PYTHONPATH=/mnt:/mnt/net01:$PYTHONPATH
    exec python3 -B /media/perf/observer_check.py "$@"
    ' bash "${args[@]}"
