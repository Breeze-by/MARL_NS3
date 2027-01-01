#!/bin/bash
set -eu
cd "$(dirname "$0")"
source ./host_paths.sh
mkdir -p .home
gui=()
control=()
if [[ ${ROSORIN_SIM_CONTROL:-0} == 1 || ${ROSORIN_SIM_CONTROL:-0} == fresh ]]; then
  ctrl="$PWD/nav/control/build"
  if [[ $ROSORIN_SIM_CONTROL == fresh ]]; then ctrl="$PWD/nav/control/fresh/build"; fi
  if [[ ${ROSORIN_FLEET:-0} == 1 ]]; then
    control+=(--ro-bind "$repo/local-runs/tbfix21/gazebo/libgazebo_transport.so.11.10.2" /usr/lib/x86_64-linux-gnu/libgazebo_transport.so.11.10.2)
  fi
  for lib in libcontroller_server_core.so libnav2_rotation_shim_controller.so; do
    control+=(--ro-bind "$ctrl/$lib" "/opt/ros/humble/lib/$lib")
  done
fi
if [[ ${ROSORIN_FLEET_STOP:-0} == 1 ]]; then
  # Opt-in 05 SLAM bundle: join workers and release helpers before exit.
  # Also uses a single TF-filtered scan subscription, validated TF updates
  # and separate observation / map integration stamps (tb_t98/motion.patch).
  # BASE install symlinks resolve to these three files in the private mount.
  slam_root="$repo/local-runs/tbdplx05/slam"
  if [[ ${ROSORIN_SLAM_SNAPSHOT:-0} == 1 ]]; then
    slam_root="$PWD/study/deploy06/slam/install"
    if [[ ${ROSORIN_SMEAR:-0} == 1 ]]; then
      control+=(--ro-bind "$PWD/study/deploy06/slam/smear/install/libkartoSlamToolbox.so" "/project/workspace/build/slam_toolbox/lib/karto_sdk/libkartoSlamToolbox.so")
    elif [[ ${ROSORIN_KARTO_FAST:-0} == 1 ]]; then
      control+=(--ro-bind "$PWD/study/deploy06/slam/fast/install/libkartoSlamToolbox.so" "/project/workspace/build/slam_toolbox/lib/karto_sdk/libkartoSlamToolbox.so")
    fi
  fi
  for file in libtoolbox_common.so libmultirobot_slam_toolbox.so multirobot_slam_toolbox_node; do
    control+=(--ro-bind "$slam_root/$file" "/project/workspace/build/slam_toolbox/$file")
  done
fi
if [[ ${ROSORIN_GUI:-0} == 1 ]]; then
  gui=(--ro-bind /tmp/.X11-unix /tmp/.X11-unix
       --ro-bind "${XAUTHORITY:-$HOME/.Xauthority}" /tmp/.Xauthority
       --setenv DISPLAY "${DISPLAY:?}" --setenv XAUTHORITY /tmp/.Xauthority)
fi
exec bwrap --unshare-user --uid 0 --gid 0 --die-with-parent \
  --ro-bind "$base/isolation/rootfs" / --tmpfs /tmp \
  --bind "$PWD/.home" /root --ro-bind /proc /proc --dev /dev --ro-bind /sys /sys \
  --ro-bind "$base" /project --ro-bind "$repo" /mnt \
  --bind "$PWD" /media --chdir /media \
  "${gui[@]}" "${control[@]}" /usr/bin/env -i DISPLAY="${DISPLAY:-}" XAUTHORITY=/tmp/.Xauthority PATH=/usr/sbin:/usr/bin:/sbin:/bin HOME=/root LANG=C.UTF-8 \
  ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-71}" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ROSORIN_SIM_CONTROL="${ROSORIN_SIM_CONTROL:-0}" \
  ROSORIN_FLEET_STOP="${ROSORIN_FLEET_STOP:-0}" \
  ROSORIN_SLAM_SNAPSHOT="${ROSORIN_SLAM_SNAPSHOT:-0}" \
  ROSORIN_SMEAR="${ROSORIN_SMEAR:-0}" ROSORIN_KARTO_FAST="${ROSORIN_KARTO_FAST:-0}" \
  ALSOFT_DRIVERS=null PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  MACHINE_TYPE=ROSOrin_Mecanum need_compile=True LIBGL_ALWAYS_SOFTWARE=1 \
  GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11471}" GAZEBO_MODEL_DATABASE_URI="" \
  /bin/bash -ec '
    source /opt/ros/humble/setup.bash
    source /project/workspace/install/setup.bash
    if [ -f /media/install/setup.bash ]; then source /media/install/setup.bash; fi
    export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:${GAZEBO_PLUGIN_PATH:-}
    export GAZEBO_MODEL_PATH=/media/install/rosorin_description/share:${GAZEBO_MODEL_PATH:-}
    exec "$@"
  ' bash "$@"
