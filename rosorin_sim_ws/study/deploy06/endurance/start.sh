#!/bin/bash
# Host, one exclusive ROS domain. Use a new name for every attempt.
set -euC
cd "$(dirname "$0")/../../.."
dir=study/deploy06/endurance
id=${1:?new attempt ID}
out=$dir/$id
test ! -e "$out"
export ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11587
export ROSORIN_SIM_CONTROL=fresh ROSORIN_FLEET=1 ROSORIN_FLEET_STOP=1 ROSORIN_SLAM_SNAPSHOT=1
flags=(ROSORIN_FIXED_GYRO=1)
test -x study/deploy06/slam/install/multirobot_slam_toolbox_node
runner=study/deploy05/endurance/run.py
if [[ ${2:-} == verify ]]; then
    # Keep all safety checks and motion identical; shorten only this grid comparison.
    flags+=(ROSORIN_CHECK_GRID=1)
    sed 's/^duration=1800$/duration=32/' "$runner" > "$out-probe.py"
    runner=$out-probe.py
fi
status=0
./ros.sh env "${flags[@]}" taskset -c 14-19,34-39 xvfb-run -a python3 -B "$runner" "/media/$out" > "$out.log" 2>&1 || status=$?
echo "$status" > "$out.status"
if [[ $status != 0 ]]; then tail -25 "$out.log"; exit "$status"; fi
python3 -B "$dir/projection.py" "$out" "${2:-normal}"
