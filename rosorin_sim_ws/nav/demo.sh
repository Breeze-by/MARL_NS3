#!/bin/bash
# Run inside ./ros.sh, with a ROS domain and Gazebo master dedicated to this demo.
set -eu
use_ekf=${1:-true}
case "$use_ekf" in true|false) ;; *) echo "usage: nav/demo.sh [true|false]" >&2; exit 2;; esac
run=$(mktemp -d /media/nav/run.XXXXXX)
echo "$run"
python3 -c 'from nav.room import room; import sys; print(room("tb1", use_ekf=sys.argv[1]=="true"))' "$use_ekf" > "$run/room.world"
env --default-signal=INT gzserver -s libgazebo_ros_init.so --verbose "$run/room.world" --ros-args --params-file /media/nav/clock.yaml -- > "$run/gazebo.log" 2>&1 &
server=$!
env --default-signal=INT ros2 launch /media/nav/single.launch.py use_ekf:="$use_ekf" > "$run/nav.log" 2>&1 &
stack=$!
trap 'kill -INT "$stack" "$server" 2>/dev/null || true; wait' EXIT
if [ "$use_ekf" = true ]; then
    python3 nav/receipts.py "$run/receipts.json"
fi
timeout 25 bash -c 'until grep -q "Managed nodes are active" "$1"; do sleep .2; done' bash "$run/nav.log"
timeout 130 ros2 action send_goal /tb1/navigate_to_pose nav2_msgs/action/NavigateToPose \
    '{pose: {header: {frame_id: map}, pose: {position: {x: 1.75, y: 0.95}, orientation: {w: 1.0}}}}' --feedback > "$run/result.log" 2>&1
tail -10 "$run/result.log"
grep -q SUCCEEDED "$run/result.log"
ros2 run nav2_map_server map_saver_cli -t /tb1/map -f "$run/slam" --ros-args -p map_subscribe_transient_local:=true
