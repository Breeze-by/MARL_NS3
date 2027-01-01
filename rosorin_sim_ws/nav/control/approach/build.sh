#!/bin/bash
set -eu
cd /media/nav/control/approach
cmake -S . -B build -DCMAKE_INSTALL_PREFIX="$PWD/install" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1 --target install
