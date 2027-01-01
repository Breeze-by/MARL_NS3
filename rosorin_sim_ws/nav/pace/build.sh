#!/bin/bash
# Inside ros.sh, without replacing the existing robot or Nav2 libraries.
set -eu
cd /media/nav/pace
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
