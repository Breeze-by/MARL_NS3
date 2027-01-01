#!/bin/bash
# Runs inside the private ROS mount. Preserve failed trials as well.
set -eu
archive=$1
shift
work=$(mktemp -d /tmp/joint-XXXXXXXX)
test "$(stat -f -c %T "$work")" = tmpfs
out=$work/${archive##*/}
mkdir "$archive"
export HOME=$work/home ROS_LOG_DIR=$work/ros-log
mkdir "$HOME" "$ROS_LOG_DIR"
rc=0
"$@" --out "$out" >"$work/mission.log" 2>&1 || rc=$?
if [[ -d "$out" ]]; then cp -a "$out"/. "$archive/"; fi
cp -a "$work"/{home,ros-log,mission.log} "$archive/"
echo "$archive exit $rc"
exit "$rc"
