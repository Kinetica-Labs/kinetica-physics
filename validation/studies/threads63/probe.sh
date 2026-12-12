#!/usr/bin/env bash
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
study=validation/studies/threads63
python3 "$study/probe.py"
flags=(-Iinclude -I"$study" -Isrc/dynamics/box_step -Isrc/world -Isrc/collision
       -O3 -DNDEBUG -std=c++17 -ffp-contract=off)
for f in World ShapeTree SolverTask ShapePairs Prepare Frame Wide; do
    extra=()
    if [[ $f == Frame ]]; then extra=(-DKP_BOX_W8); fi
    if [[ $f == Wide ]]; then extra=(-mavx2 -fno-math-errno); fi
    g++ "${flags[@]}" "${extra[@]}" -c "build/probe/$f.cpp" -o "build/probe/$f.o"
done
libs=(build/probe/{World,ShapeTree,SolverTask,ShapePairs,Prepare,Frame,Wide}.o build/src/libkinetica-physics.a -lpthread)
g++ build/validation/engines/CMakeFiles/compare-ours.dir/ours.cpp.o "${libs[@]}" -o bin/probe
g++ "${flags[@]}" -Iinput/validation/engines -DKP_EQUAL_MODE -DKP_EQUAL_PRIVATE build/equal4.cpp "${libs[@]}" -o bin/probe-equal
sha256sum bin/probe bin/probe-equal build/probe/* build/src/libkinetica-physics.a
