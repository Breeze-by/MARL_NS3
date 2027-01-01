#!/bin/bash
# Isolated launch shutdown with real ROSORIN physics and localization, idle task endpoints.
set -euo pipefail
cd "$(dirname "$0")"
source ../../host_paths.sh
overlay=$(mktemp)
trap 'rm -f "$overlay"' EXIT
PYTHONPATH="$ws" /usr/bin/python3 -B -c 'from team import REPO, baseline, ordered_shutdown
print(ordered_shutdown((REPO / baseline.LAUNCHER).read_text()))' > "$overlay"
timeout 65 bwrap --die-with-parent --unshare-user --uid 0 --gid 0 --unshare-net --unshare-pid --unshare-ipc \
    --ro-bind "$base/isolation/rootfs" / --tmpfs /tmp --tmpfs /root --dev /dev --proc /proc \
    --ro-bind /sys /sys --ro-bind "$repo" /mnt --ro-bind "$ws" /media --ro-bind "$base" /project \
    --ro-bind "$overlay" /tmp/derived.py \
    --ro-bind "$repo/local-runs/rosorindds1/libfastrtps.so.2.6.12" /opt/ros/humble/lib/libfastrtps.so.2.6.12 \
    --ro-bind "$repo/local-runs/tbfix21/gazebo/libgazebo_transport.so.11.10.2" /usr/lib/x86_64-linux-gnu/libgazebo_transport.so.11.10.2 \
    --chdir /tmp /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root LANG=C.UTF-8 \
    ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 /bin/bash -ec '
    source /opt/ros/humble/setup.bash
    source /project/workspace/install/setup.bash
    source /usr/share/gazebo-11/setup.sh
    export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:$GAZEBO_PLUGIN_PATH
    export PYTHONPATH=/tmp:/media:/mnt:/mnt/net01:$PYTHONPATH
    export GAZEBO_MODEL_DATABASE_URI= GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11492
    exec python3 -B /media/nav/shutdown/probe.py
    '
