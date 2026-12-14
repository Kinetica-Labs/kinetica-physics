#!/usr/bin/env bash
# Для f2928c4. Box3D и его библиотека собраны по ../box.sh.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
v=validation/studies/threads63/kernel
python3 "$v/instrument.py"
d=build/detail
b=research/refs/box3d
ref=${BOX_BUILD:-build/box3d}/src
flags=(-O3 -std=c++17 -ffp-contract=off -DNDEBUG)
cc -c -O3 -DNDEBUG -DBOX3D_VALIDATE -fvisibility=hidden -ffp-contract=off -std=gnu17 -I"$b/include" -I"$ref" -I"$b/src" "$d/solver.c" -o "$d/solver.o"
g++ "${flags[@]}" -Iinput/validation/engines -I"$b/include" "$d/box3d.cpp" "$d/solver.o" "$ref/libbox3d.a" -lpthread -o bin/detailB
for src in World ShapePairs Frame Continuous; do
    g++ "${flags[@]}" -Iinclude -Isrc/dynamics/box_step -Isrc/world -DKP_BOX_W8 -include "$v/Detail.h" -c "$d/$src.cpp" -o "$d/$src.o"
done
libs=("$d"/{Frame,World,ShapePairs,Continuous}.o build/src/libkinetica-physics.a -lpthread)
g++ build/validation/engines/CMakeFiles/compare-ours.dir/ours.cpp.o "${libs[@]}" -o bin/detailM
g++ "${flags[@]}" -Iinclude -Iinput/validation/engines -DKP_EQUAL_MODE -DKP_EQUAL_PRIVATE build/equal4.cpp "${libs[@]}" -o bin/detail-equal
sha256sum bin/detail* "$d"/* "$ref/libbox3d.a" >raw/initial/binaries
for scene in rain1000 pyramid1000; do
    for engine in detailB detailM; do
        if [[ $engine == detailB ]]; then
            args=(1 7.5 15)
            oracle="raw/full/Btime-$scene.csv"
        else
            args=(realtime 1 --box3d --hertz=7.5)
            oracle="raw/base/$scene.csv"
        fi
        KP_THREADS=1 PHASES_OUT="raw/initial/$scene-detail.csv" STRESS_PASS=verify STRESS_SCENE=$scene \
            bin/$engine "${args[@]}" >"raw/initial/$scene-$engine.csv"
        sed '/^PROFILE,/d' "raw/initial/$scene-$engine.csv" |cmp "$oracle" -
    done
done
