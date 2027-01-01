#!/bin/bash
# Replay only tbrx3112 in a private network, IPC, PID and mount namespace.
# DDS_LIB, OBSERVER, MEMCHECK_DIR and ASAN=1 are optional diagnostic inputs.
set -eu
cd "$(dirname "$0")"
source ../host_paths.sh
out=$(mktemp -d "$ws/perf/replay.XXXXXX")
echo "$out"
name=libfastrtps.so.2.6.12
original=$repo/local-runs/rosorindds1/$name
lib=${DDS_LIB:-$original}
observer=${OBSERVER:-$repo/local-runs/tbrx3112/rosorin/observe.py}
printf 'DDS_LIB=%s\nOBSERVER=%s\nASAN=%s\nMEMCHECK_DIR=%s\n' "$lib" "$observer" "${ASAN:-0}" "${MEMCHECK_DIR:-}" > "$out/inputs"
args=()
mounts=()
if [[ -n "${MEMCHECK_DIR:-}" ]]; then
    if [[ ${ASAN:-0} == 1 ]]; then echo 'Choose ASAN or Memcheck separately' >&2; exit 2; fi
    mounts+=(--tmpfs /usr/lib)
    for dir in "$base"/isolation/rootfs/usr/lib/*; do mounts+=(--ro-bind "$dir" "/usr/lib/${dir##*/}"); done
    mounts+=(--ro-bind "$MEMCHECK_DIR/vg" /tmp/vg --ro-bind "$MEMCHECK_DIR/dbg/usr/lib/debug" /usr/lib/debug)
    args=(/tmp/vg/usr/bin/valgrind --error-exitcode=96 --suppressions=/media/perf/loader.supp --num-callers=36 --leak-check=full --show-leak-kinds=definite --errors-for-leak-kinds=none --undef-value-errors=no)
fi
exec bwrap --die-with-parent --unshare-user --uid 0 --gid 0 --unshare-net --unshare-pid --unshare-ipc \
    --ro-bind "$base/isolation/rootfs" / --tmpfs /tmp --tmpfs /root --dev /dev --proc /proc \
    --ro-bind /sys /sys --ro-bind "$base" /project --ro-bind "$repo" /mnt --ro-bind "$ws" /media \
    --bind "$out" /tmp/output --ro-bind "$observer" /mnt/tools/exp02/observe.py \
    --ro-bind "$original" "/tmp/publisher/$name" --ro-bind "$lib" "/mnt/local-runs/rosorindds1/$name" \
    --ro-bind "$lib" "/opt/ros/humble/lib/$name" "${mounts[@]}" --chdir /mnt \
    /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root LANG=C.UTF-8 \
    ASAN="${ASAN:-0}" ASAN_OPTIONS="${ASAN_OPTIONS:-}" VALGRIND_LIB=/tmp/vg/usr/libexec/valgrind \
    ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 /bin/bash -ec '
    source /opt/ros/humble/setup.bash
    source /project/workspace/install/setup.bash
    export PYTHONPATH=/mnt:/mnt/net01:$PYTHONPATH
    export LD_LIBRARY_PATH=/tmp/publisher:$LD_LIBRARY_PATH
    exec python3 -B /media/perf/replay_observer.py "$@"
    ' bash "$@" -- "${args[@]}"
