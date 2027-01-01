#!/bin/bash
set -eu
cd /media/study/deploy05/perturb_build
mkdir -p build
patch --batch --fuzz=0 -o build/drive.cpp ../../../drive/parking-build/drive.cpp < gains.patch
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
