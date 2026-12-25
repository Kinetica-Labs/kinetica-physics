#!/usr/bin/env bash
# Оболочка d971ad1 сохраняет все строки FRAME_TIMES_OUT.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
cmake -S research/refs/box3d -B build/box3d -DCMAKE_BUILD_TYPE=Release \
    -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF -DBOX3D_BENCHMARKS=OFF
cmake --build build/box3d --target box3d -j 4
g++ -O3 -DNDEBUG -std=c++17 -ffp-contract=off -Iresearch/refs/box3d/include \
    input/validation/engines/box3d.cpp build/box3d/src/libbox3d.a -lpthread -o bin/Btime
sha256sum bin/Btime bin/B input/validation/engines/{box3d.cpp,common.h} build/box3d/src/libbox3d.a >raw/full/box.sha256
for scene in rain1000 pyramid1000; do
    for b in B Btime; do
        KP_THREADS=1 STRESS_SCENE=$scene STRESS_PASS=verify bin/$b 1 7.5 15 >raw/full/$b-$scene.csv
    done
    cmp raw/full/B-$scene.csv raw/full/Btime-$scene.csv
done
