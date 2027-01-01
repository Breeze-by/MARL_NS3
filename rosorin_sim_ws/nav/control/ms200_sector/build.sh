#!/bin/bash
set -eu
cd /media/nav/control/ms200_sector
mkdir -p build
patch --batch --fuzz=0 -o build/sector_ms200.cpp ../../../drive/ms200.cpp < sector.patch
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
