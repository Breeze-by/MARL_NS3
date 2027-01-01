#!/bin/bash
# 1800 simulated seconds of the original six-point loop, independent of long03.
set -euC
cd "$(dirname "$0")/../../.."
dir=study/deploy06/endurance
id=${1:?unique name}
test ! -e "$dir/$id"
export ROS_DOMAIN_ID=88 GAZEBO_MASTER_URI=http://127.0.0.1:11588
export ROSORIN_SIM_CONTROL=fresh ROSORIN_FLEET=1 ROSORIN_FLEET_STOP=1 ROSORIN_SLAM_SNAPSHOT=1 ROSORIN_KARTO_FAST=1
export ROSORIN_SMEAR=1
rc=0
./ros.sh env ROSORIN_FIXED_GYRO=1 taskset -c 62-73 xvfb-run -a bash "$dir/private.sh" "$id" >"$dir/$id.log" 2>&1 || rc=$?
echo "$rc" >"$dir/$id.status"
if [[ $rc != 0 ]]; then tail -25 "$dir/$id.log"; exit "$rc"; fi
grep -q 'ROSOrinKarto06b smear=1 node=' "$dir/$id/nav.log"
python3 -B "$dir/projection.py" "$dir/$id"
