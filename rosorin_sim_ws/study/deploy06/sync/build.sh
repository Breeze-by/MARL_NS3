#!/bin/bash
set -eu
cd /media/study/deploy06/sync
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
