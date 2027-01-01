#!/bin/bash
# Inside ros.sh, one isolated ROS domain and Gazebo master per invocation.
set -eu
case_id=$1
rate=${2:-1}
planner=${3:-smac}
arrival=${4:-anchor}
if [[ $planner == navfn && $# -lt 4 ]]; then arrival=baseline; fi
variant=
if [[ ${ROSORIN_SIM_CONTROL:-0} == fresh ]]; then variant=-fresh; fi
builder=(nav.qualify)
if [[ ${5:-} == parking ]]; then
    builder=(drive.parking drive/parking-build qualify)
    variant+=-parking
fi
out=$(mktemp -d "/media/nav/test-$case_id-$planner-$arrival$variant.XXXXXX")
echo "$out"
python3 -m "${builder[@]}" world "$case_id" "$rate" "${5:-}" >"$out/scene.world"
env --default-signal=INT gzserver --seed 1391281982 -s libgazebo_ros_init.so --verbose "$out/scene.world" --ros-args --params-file /media/nav/clock.yaml -- >"$out/gazebo.log" 2>&1 &
server=$!
relay=
if [[ $case_id == delayed || $case_id == sparse ]]; then
    env --default-signal=INT python3 -m nav.scan_trial "$case_id" >"$out/scan.log" 2>&1 &
    relay=$!
fi
loop=false
if [[ $case_id == loop-on ]]; then loop=true; fi
env --default-signal=INT ros2 launch /media/nav/single.launch.py use_ekf:=true loop_closing:="$loop" planner:="$planner" arrival:="$arrival" >"$out/nav.log" 2>&1 &
stack=$!
shutdown() {
    local status=$?
    trap - EXIT
    set +e
    for pid in $relay "$stack" "$server"; do
        kill -INT "$pid" 2>/dev/null
        wait "$pid"
        code=$?
        echo "$pid $code" >>"$out/exit.log"
        if [[ $code != 0 && $code != 130 ]]; then status=$code; fi
    done
    exit "$status"
}
trap shutdown EXIT
python3 nav/receipts.py "$out/receipts.json"
timeout 30 bash -c "until grep -q \"Managed nodes are active\" $out/nav.log; do sleep .2; done"
if [[ $variant == -fresh* ]]; then
    pid=$(sed -n 's/^.*\[controller_server-[0-9]*\]: process started with pid \[\([0-9]*\)\].*$/\1/p' "$out/nav.log")
    for lib in libcontroller_server_core.so libnav2_rotation_shim_controller.so; do
        inode=$(stat -c %i "/media/nav/control/fresh/build/$lib")
        awk -v id="$inode" -v lib="$lib" '$2~/x/ && $5==id && $6=="/opt/ros/humble/lib/"lib {print; found=1} END{exit !found}' \
            "/proc/$pid/maps" >>"$out/control-libraries.txt"
    done
    if [[ $arrival == approach ]]; then
        lib=/media/nav/control/approach/install/lib/librosorin_approach.so
        awk -v id="$(stat -c %i "$lib")" '$2~/x/ && $5==id && $6~/librosorin_approach.so$/ {print; found=1} END{exit !found}' \
            "/proc/$pid/maps" >>"$out/control-libraries.txt"
    fi
fi
python3 -m nav.qualify run "$case_id" "$out" "$rate" "$planner" "$arrival"
