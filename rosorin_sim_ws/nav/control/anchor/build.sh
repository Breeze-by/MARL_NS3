#!/bin/bash
# Inside ros.sh. Keep the plugin separate from the frozen controller binaries.
set -eu
cd /media/nav/control/anchor
cmake -S . -B build -DCMAKE_INSTALL_PREFIX="$PWD/install" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1 --target install
