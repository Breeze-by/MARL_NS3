#!/usr/bin/env bash
# Use only disposable ROS domains, keystores and loopback interfaces.
set -euo pipefail
repo=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
base="$repo/../../base-01-econ"
lib=libfastrtps.so.2.6.12
file="$repo/local-runs/tbfix21/dds/$lib"

for test in secure_dds:SecureDDSTest gateway:GatewayTests; do
    timeout 45s bwrap --die-with-parent --unshare-user --uid 0 --gid 0 \
        --unshare-net --unshare-pid --unshare-ipc --ro-bind "$base/isolation/rootfs" / \
        --ro-bind "$file" "/opt/ros/humble/lib/$lib" --tmpfs /tmp --tmpfs /root --dev /dev --proc /proc \
        --ro-bind /sys /sys --ro-bind "$base" /project --ro-bind "$repo" /mnt --chdir /mnt \
        /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root LANG=C.UTF-8 ROS_LOCALHOST_ONLY=1 \
        RMW_IMPLEMENTATION=rmw_fastrtps_cpp OPENBLAS_NUM_THREADS=1 TEST="$test" \
        EXPECTED_INODE="$(stat -c %i "$file")" /bin/bash -ec '
        source /opt/ros/humble/setup.bash
        source /project/workspace/install/setup.bash
        export PYTHONPATH=/mnt/net01:/mnt/net01e/followup01:$PYTHONPATH
        exec python3 -B -
        ' <<'PY'
from importlib import import_module
import os
from pathlib import Path

module, name = os.environ["TEST"].split(":")
fixture = getattr(import_module("tools.tb_t98.test_"+module),name)()
fixture.exercise()
if not any("libfastrtps.so.2.6.12" in line and line.split()[4]==os.environ["EXPECTED_INODE"]
           for line in Path("/proc/self/maps").read_text().splitlines()):
    raise RuntimeError("Rebuilt Fast DDS was not loaded")
print(name,"PASS: matched Fast DDS inode")
PY
done
