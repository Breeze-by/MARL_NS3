#!/usr/bin/env bash
# Empty world, independent network and private process tree. Success requires
# the exact rebuilt transport and a normal, bounded server exit.
set -euo pipefail
repo=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
lib=libgazebo_transport.so.11.10.2
file="$repo/local-runs/tbfix21/gazebo/$lib"
timeout 70s bwrap --die-with-parent --unshare-user --uid 0 --gid 0 \
    --unshare-net --unshare-pid --unshare-ipc --ro-bind "$repo/../../base-01-econ/isolation/rootfs" / \
    --ro-bind "$file" "/usr/lib/x86_64-linux-gnu/$lib" --tmpfs /tmp --dev /dev --proc /proc \
    --ro-bind "$repo/tools/tb_t98" /mnt --ro-bind /sys /sys --chdir /tmp \
    /usr/bin/env -i PATH=/usr/bin:/bin HOME=/tmp LANG=C.UTF-8 \
    EXPECTED_INODE="$(stat -c %i "$file")" /bin/bash -ec '
    source /usr/share/gazebo-11/setup.sh
    export GAZEBO_MODEL_DATABASE_URI= GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345
    g++ -fPIC -shared /mnt/server_stop.cc -o /tmp/stop.so $(pkg-config --cflags --libs gazebo protobuf) -std=c++17 -pthread
    exec python3 -B -
    ' <<'PY'
import os
import subprocess
import time
from pathlib import Path

world = Path("/usr/share/gazebo-11/worlds/empty.world").read_text()
stop = '<plugin name="tb_server_stop" filename="/tmp/stop.so"><session_id>21</session_id></plugin>'
Path("test.world").write_text(world.replace("</world>",stop+"</world>"))
log = Path("server.log")
with log.open("x") as stream:
    server = subprocess.Popen(["gzserver","--verbose","--pause","/tmp/test.world"],
                              stdout=stream,stderr=subprocess.STDOUT)
try:
    deadline = time.monotonic()+15
    while f"Waffle server stop ready session=21 pid={server.pid}" not in log.read_text():
        if server.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError("Stop plugin did not become ready")
        time.sleep(.02)
    maps = Path(f"/proc/{server.pid}/maps").read_text()
    if not any("libgazebo_transport.so.11.10.2" in line and line.split()[4] == os.environ["EXPECTED_INODE"]
               for line in maps.splitlines()):
        raise RuntimeError("Expected rebuilt transport was not loaded")
    with open("/tmp/waffle-stop-21.fifo","wb") as fifo:
        fifo.write(b"S")
    if server.wait(timeout=15) != 0 or f"Waffle server stop published session=21 pid={server.pid}" not in log.read_text():
        raise RuntimeError(f"ServerControl shutdown failed with status {server.returncode}")
finally:
    if server.poll() is None:
        server.kill()
        server.wait()
    print(log.read_text())
print("Gazebo transport PASS: matched inode, empty world, ServerControl, clean process exit")
PY
