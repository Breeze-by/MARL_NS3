#!/bin/bash
set -eu
cd /media/study/deploy05/dynamic_build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
