#!/usr/bin/env bash
# После probe.sh. На N=1 измеряем только контактную часть проходов.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
mkdir -p raw/chain
v=validation/studies/threads63
# В этом приборе pack включает также сдвиг, обработку сочленений и
# вызовы вокруг solve. Общая сумма интервалов остаётся временем шага.
sed -e '/^    void solve(Pass phase,ColorPass\& round) {/a\
        probe::mark(probe::pack);\
        struct End { ~End() { probe::mark(probe::solve); } } end;' \
    -e 's/probe::mark(probe::solve);$/probe::mark(probe::pack);/' \
    build/probe/Frame.cpp >build/ChainFrame.cpp
test "$(grep -c 'probe::mark(probe::solve)' build/ChainFrame.cpp)" = 1
flags=(-O3 -std=c++17 -DNDEBUG -ffp-contract=off -Iinclude -I"$v" -Ibuild/probe -Isrc/dynamics/box_step)
g++ "${flags[@]}" -DKP_BOX_W8 -c build/ChainFrame.cpp -o build/ChainFrame.o
g++ "${flags[@]}" -Iinput/validation/engines -DKP_EQUAL_MODE -DKP_EQUAL_PRIVATE build/equal4.cpp \
    build/probe/{World,ShapeTree,SolverTask,ShapePairs,Prepare,Wide}.o build/ChainFrame.o \
    build/src/libkinetica-physics.a -lpthread -o bin/chain
sha256sum bin/chain build/ChainFrame.cpp build/src/libkinetica-physics.a >raw/chain/sha256
path=input/kp-scenes-canon/heap-64.txt
EDITOR_SCENE="$path" KP_TOLERANCES="$path.tol" KP_THREADS=1 FRAMES=120 \
    PHASES_OUT=raw/chain/test.csv bin/chain hash >raw/chain/hash
cmp raw/chain/hash raw/equal/heap-64/base
touch raw/chain/checked
