#!/bin/bash
set -eu
id=$1
archive=/media/study/deploy06/endurance
work=$(mktemp -d /tmp/endurance-XXXXXXXX)
out=$work/run
test "$(stat -f -c %T "$work")" = tmpfs
avail=$(df -Pk "$work" | awk 'NR==2 {print $4}')
test "$avail" -gt 1048576
export ROS_LOG_DIR=$work/ros-log HOME=$work/home
mkdir -p "$HOME"
archive_data() {
    local status=$?
    trap - EXIT
    mkdir "$archive/$id"
    cp -a "$out"/. "$archive/$id/"
    cp -a "$work"/{ros-log,home,progress.log} "$archive/$id/"
    exit "$status"
}
trap archive_data EXIT
# Observe on a separate process. A busy disk cannot block the mission thread.
monitor() {
    local pid=$1
    while kill -0 "$pid" 2>/dev/null; do
        date -u +%FT%TZ
        df -Pk "$work" | tail -1
        if [[ -s "$out/events.jsonl" && ! -f "$out/runtime.json" ]]; then
            python3 -B "$archive/witness.py" "$out"
        fi
        if [[ -s "$out/trace.csv" ]]; then
            tail -1 "$out/trace.csv" |cut -d, -f1-4,21,24,26,27
            tail -1 "$out/events.jsonl"|cut -c1-120
            grep -F ROSOrinSnapshot06 "$out/nav.log" |tail -1
        fi
        if [[ -s "$out/runtime.json" ]]; then sleep 20; else sleep 2; fi
    done
}
env --default-signal=INT python3 -B study/deploy05/endurance/run.py "$out" &
runner=$!
monitor "$runner" | tee "$work/progress.log" &
watcher=$!
rc=0
wait "$runner" || rc=$?
wait "$watcher"
exit "$rc"
