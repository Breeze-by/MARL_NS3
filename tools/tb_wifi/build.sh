#!/usr/bin/env bash
# The host and the ROS namespace use this same ns-3.40 build.
set -euo pipefail
here=$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -P "$here/../.." && pwd)
ns="$repo/../ns3-lto-portable-followup02/build"
dest=${1:-"$repo/local-runs/tbwdev22/native"}
mkdir -p "$dest/lib"
if [[ -e "$dest/wifi-link" ]]; then
    echo "Choose a new output directory to preserve the existing build" >&2
    exit 1
fi
libs=("$ns"/lib/libns3.40-*.so)
test "${#libs[@]}" -eq 13
cp "${libs[@]}" "$dest/lib/"
g++ -std=c++17 -O2 -DNDEBUG -Wall -Wextra -isystem "$ns/include" "$here/wifi-link.cc" \
    -Wl,--no-as-needed -Wl,-rpath,'$ORIGIN/lib' "$dest"/lib/libns3.40-*.so \
    -Wl,--as-needed -lz -pthread -o "$dest/wifi-link"

