#!/bin/bash
# Host side. Only route transient recordings to the private ROS bundle's
# tmpfs. Keep heartbeat publication in the actual mission executor.
set -euC
cd "$(dirname "$0")/../../.."
dir=study/deploy06/endurance
id=${1:?unique attempt}
test ! -e "$dir/$id"
export ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11587
export ROSORIN_SIM_CONTROL=fresh ROSORIN_FLEET=1 ROSORIN_FLEET_STOP=1 ROSORIN_SLAM_SNAPSHOT=1
rc=0
./ros.sh env ROSORIN_FIXED_GYRO=1 taskset -c 14-19,34-39 xvfb-run -a bash "$dir/private.sh" "$id" >"$dir/$id.log" 2>&1 || rc=$?
echo "$rc" >"$dir/$id.status"
if [[ $rc != 0 ]]; then tail -25 "$dir/$id.log"; exit "$rc"; fi
python3 -B "$dir/projection.py" "$dir/$id"
