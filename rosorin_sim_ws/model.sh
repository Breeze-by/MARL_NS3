#!/bin/bash
set -eu
xacro "$(ros2 pkg prefix --share rosorin_description)/urdf/rosorin.xacro" >drive/vendor.urdf
python3 -m drive.description
