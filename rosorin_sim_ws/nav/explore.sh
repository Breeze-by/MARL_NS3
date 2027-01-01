#!/bin/bash
# Run inside ros.sh with independent ROS domain and Gazebo master.
set -eu
case_id=$1
seed=$2
out=$(mktemp -d "/media/nav/solo-$case_id.XXXXXX")
echo "$out"
echo "$seed" >"$out/seed"
pace=()
if [[ ${4:-fixed} == deploy ]]; then pace=(--deploy "${6:-uniform}" --stop-session "$$"); fi
builder=(nav.scenes)
if [[ ${7:-} == parking ]]; then builder=(drive.parking drive/parking-build scenes); fi
python3 -m "${builder[@]}" world "$case_id" "$out/scene.world" --rate "${3:-0.25}" "${pace[@]}"
env --default-signal=INT gzserver --seed "$seed" -s libgazebo_ros_init.so --verbose "$out/scene.world" --ros-args --params-file /media/nav/clock.yaml -- > "$out/gazebo.log" 2>&1 &
server=$!
env --default-signal=INT ros2 launch /media/nav/single.launch.py use_ekf:=true > "$out/nav.log" 2>&1 &
stack=$!
shutdown() {
    if (( ${#pace[@]} )); then
        for pid in "$stack" "$server"; do
            if [[ $pid == "$server" && -p /tmp/waffle-stop-$$.fifo ]]; then
                timeout 2 bash -c 'printf S > "$1"' bash "/tmp/waffle-stop-$$.fifo" || true
            else
                kill -INT "$pid" 2>/dev/null || true
            fi
            if ! timeout 15 tail --pid="$pid" -s .1 -f /dev/null; then
                kill -KILL "$pid" 2>/dev/null || true
            fi
            code=0
            wait "$pid" || code=$?
            echo "$pid $code" >> "$out/exit.log"
        done
    else
        kill -INT "$stack" "$server" 2>/dev/null || true
        wait
    fi
}
trap shutdown EXIT
if [[ ${4:-fixed} == deploy ]]; then
    timeout 20 bash -c 'until test -s "$1"; do sleep .1; done' bash "$out/pace.csv"
fi
python3 nav/receipts.py "$out/receipts.json"
timeout 30 bash -c 'until grep -q "Managed nodes are active" "$1"; do sleep .2; done' bash "$out/nav.log"
python3 -m nav.explore "$out" "${4:-fixed}" "${5:-120}" > "$out/steps.jsonl"
shutdown
trap - EXIT
python3 - "$case_id" "$out" <<'PY'
import json, sys
from nav.scenes import score
from pathlib import Path
folder = Path(sys.argv[2])
run = json.loads((folder/'run.json').read_text())
report = score(sys.argv[1], folder/'capture', run['start_ns'], run['end_ns'])
(folder/'coverage.json').write_text(json.dumps(report,allow_nan=False))
del report['curve']
print(report)
if run['mode']=='deploy':
    from nav.pace.report import summarize
    print(summarize(folder, run))
    codes = [int(line.split()[1]) for line in (folder/'exit.log').read_text().splitlines()]
    if (len(codes)!=2 or codes[0] not in (0,130) or codes[1]!=0 or
            'Waffle server stop published' not in (folder/'gazebo.log').read_text()):
        raise SystemExit(f'Review launch and gzserver exits: {codes}')
if run['contacts'] or not run['history'] or report['status']=='missing_data':
    raise SystemExit('Review physical contacts, motion or map evidence')
PY
