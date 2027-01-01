#!/bin/bash
# Inside ./ros.sh. Build from the baseline sources in a separate tree.
set -eu
cd /media/nav/control/fresh
mkdir -p src
cp ../CMakeLists.txt local_transform.hpp src/
for unit in controller_server shim; do
  patch --batch --fuzz=0 -o "src/$unit.cpp" "../$unit.cpp" <"$unit.patch"
done
cmake -S src -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
