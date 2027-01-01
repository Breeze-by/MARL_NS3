#!/bin/bash
set -eu
export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1
env --default-signal=INT /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher \
    --ros-args -p "robot_description:=$(cat /media/rosorin.urdf)" &
publisher=$!
env --default-signal=INT /opt/ros/humble/lib/joint_state_publisher/joint_state_publisher &
joints=$!
trap 'kill -INT "$publisher" "$joints" 2>/dev/null || true; wait' EXIT
rviz2 -d /media/view/rosorin.rviz
