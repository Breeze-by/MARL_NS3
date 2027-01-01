#!/bin/bash
# Replay only the failed lifecycle transition on a disposable, isolated DDS graph.
set -euo pipefail
cd "$(dirname "$0")"
source ../../host_paths.sh
lib=libfastrtps.so.2.6.12
file="$repo/local-runs/rosorindds1/$lib"
timeout 40s bwrap --die-with-parent --unshare-user --uid 0 --gid 0 --unshare-net --unshare-pid --unshare-ipc \
    --ro-bind "$base/isolation/rootfs" / --ro-bind "$file" "/opt/ros/humble/lib/$lib" --tmpfs /tmp \
    --tmpfs /root --dev /dev --proc /proc --ro-bind /sys /sys --ro-bind "$repo" /mnt --chdir /mnt \
    /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root LANG=C.UTF-8 ROS_LOCALHOST_ONLY=1 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp OPENBLAS_NUM_THREADS=1 EXPECTED_INODE="$(stat -c %i "$file")" \
    /bin/bash -ec 'source /opt/ros/humble/setup.bash; exec python3 -B -' <<'PY'
import os
from pathlib import Path
import signal
import subprocess
import yaml
import rclpy
from rosgraph_msgs.msg import Clock
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from tools.tb_t98 import secure_dds

secure_dds.create(secure_dds.ROOT)
os.environ.update(secure_dds.security_env(secure_dds.ROOT, 93))
config = yaml.safe_load(Path('local-runs/tbov09/p1f1a2/peer_nav2_tb1.yaml').read_text())
Path('/tmp/bt.yaml').write_text(yaml.safe_dump({'tb1': {'bt_navigator': config['bt_navigator']}}))
rclpy.init()
node = rclpy.create_node('bt_lifecycle_test')
clock = node.create_publisher(Clock, '/clock', 10)
node.create_timer(.01, lambda: clock.publish(Clock(clock=node.get_clock().now().to_msg())))
client = node.create_client(ChangeState, '/tb1/bt_navigator/change_state')
bt = subprocess.Popen(['/opt/ros/humble/lib/nav2_bt_navigator/bt_navigator',
    '--ros-args', '-r', '__node:=bt_navigator', '-r', '__ns:=/tb1', '--params-file', '/tmp/bt.yaml',
    '-r', '/tf:=tf', '-r', '/tf_static:=tf_static', '-r', '/scan:=/tb1/scan'])
try:
    assert client.wait_for_service(timeout_sec=8)
    maps = Path(f'/proc/{bt.pid}/maps').read_text().splitlines()
    assert any('libfastrtps.so.2.6.12' in row and row.split()[4] == os.environ['EXPECTED_INODE'] for row in maps)
    for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_CLEANUP):
        future = client.call_async(ChangeState.Request(transition=Transition(id=step)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        assert future.done() and future.result().success, (step, bt.poll())
        print('OK lifecycle transition', step, flush=True)
finally:
    bt.send_signal(signal.SIGINT)
    print('BT exit', bt.wait(timeout=8))
    node.destroy_node()
    rclpy.shutdown()
assert bt.returncode == 0
PY
