#!/bin/bash
# Из корня снимка. engines/ и kp-scenes-canon/ взяты из d971ad1.
set -euo pipefail
export LC_ALL=C
test "$(g++ -dumpfullversion)" = 11.4.0
mkdir -p bin raw
cpu=(nice -n 19 ionice -c3 taskset -c 10,11,22,23)
cxx=("${cpu[@]}" g++ -O3 -DNDEBUG -std=c++17 -ffp-contract=off)
if [[ "$1" == B ]]; then
    "${cpu[@]}" cmake -S research/refs/box3d -B build/box3d -DCMAKE_BUILD_TYPE=Release \
        -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF -DBOX3D_BENCHMARKS=OFF
    "${cpu[@]}" cmake --build build/box3d --target box3d -j 4
    "${cxx[@]}" -Iresearch/refs/box3d/include engines/box3d.cpp build/box3d/src/libbox3d.a -lpthread -o bin/B
else
    "${cpu[@]}" cmake -B build -DCMAKE_BUILD_TYPE=Release -DKP_GPU=OFF
    "${cpu[@]}" cmake --build build --target kinetica-physics -j 4
    # У d971ad1 режим M фиксирован. Аргументы обеих пар задаются одним прибором.
    sed -e 's/world.soft.substeps = 32;/world.soft.substeps = substeps;/' \
        -e 's/contactHertz = 240;/contactHertz = substeps == 4 ? 30 : 240;/' \
        -e 's/jointHertz = 480;/jointHertz = substeps == 4 ? 60 : 480;/' \
        -e '/^void simulate/i int substeps = 32;' \
        -e '/const std::string name = "kinetica realtime 32/c\    if (argc != 4) return 2;\n    substeps = std::atoi(argv[2]);\n    const std::string name = "kinetica realtime " + std::to_string(substeps) + " --box3d";' \
        -e 's/std::string(argv\[2\]) != "32"/(substeps != 32 \&\& substeps != 4)/' \
        engines/equal_ours.cpp > build/parity.cpp
    flags=(-Iinclude -Iengines)
    lib=(build/src/libkinetica-physics.a -lpthread)
    "${cxx[@]}" "${flags[@]}" -DKP_EQUAL_PRIVATE -DKP_EQUAL_MODE build/parity.cpp "${lib[@]}" -o "bin/$1"
    if [[ "$1" == P0 ]]; then
        "${cxx[@]}" "${flags[@]}" engines/equal_overlap.cpp "${lib[@]}" -o bin/depth
        sha256sum bin/depth build/parity.cpp engines/{common.h,equal_ours.cpp,equal_overlap.cpp}
    fi
fi
sha256sum "bin/$1" kp-scenes-canon/* > "raw/$1.sha256"
head -1 "raw/$1.sha256"
