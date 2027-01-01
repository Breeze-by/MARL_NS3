#!/bin/bash
# Offline only. Mount all recorded data and source trees read-only.
set -eu
cd "$(dirname "$0")"
source ../host_paths.sh
exec bwrap --unshare-user --uid 0 --gid 0 --die-with-parent --unshare-net \
  --ro-bind "$base/isolation/rootfs" / --tmpfs /tmp \
  --ro-bind /proc /proc --dev /dev --ro-bind /sys /sys \
  --ro-bind "$base" /project --ro-bind "$repo" /mnt \
  --ro-bind "$ws" /media --chdir /mnt \
  --ro-bind "$HOME/.local/lib/python3.10/site-packages" /tmp/rl02-python \
  /usr/bin/env -i PATH=/usr/sbin:/usr/bin:/sbin:/bin HOME=/tmp LANG=C.UTF-8 \
  PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  /bin/bash -ec '
    source /opt/ros/humble/setup.bash
    source /project/workspace/install/setup.bash
    export PYTHONPATH=/media:/mnt:/mnt/net01:/mnt/workspace/gz01:/mnt/workspace/rl04:/mnt/workspace/rl02:/mnt/workspace/rl01:/mnt/workspace/src/multi_robot_exploration:/tmp/rl02-python:${PYTHONPATH:-}
    exec python3 -B /media/perf/bench.py "$@"
  ' bash "$@"
