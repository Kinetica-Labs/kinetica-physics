#!/usr/bin/env bash
# Тот же код для процессора без AVX2. Не определяем KP_BOX_W8 в Frame.cpp.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
d=raw/scalar
obj=build/scalar
mkdir -p "$d" "$obj"
flags=(-O3 -DNDEBUG -std=c++17 -ffp-contract=off)
scalar_build() {
    local frame="$obj/Frame-$3.o" dir="$1/src/dynamics/box_step"
    local options=("${flags[@]}" -I"$1/include")
    g++ "${options[@]}" -c "$dir/Frame.cpp" -o "$frame"
    g++ "${options[@]}" validation/engines/ours.cpp "$frame" "$2" -lpthread -o "bin/compare-$3"
    g++ "${options[@]}" validation/studies/StateHash.cpp examples/scenes/{StandardScenes,ExactScenes}.cpp \
        "$frame" "$2" -lpthread -o "bin/hash-$3"
    sha256sum "$dir/Frame.cpp" "$frame" "$2" "bin/compare-$3" "bin/hash-$3" >>"$d/sha256"
}
scalar_build input/base bin/M0.a scalar0
scalar_build . build/src/libkinetica-physics.a scalar
cat >"$obj/main.cpp" <<'CPP'
#include "Check.h"
void boxStepTests();
void boxStepParallelTests();
int main() {
    boxStepTests();
    boxStepParallelTests();
    std::printf("проверок %d, отказов %d\n",kp::test::checks,kp::test::failures);
    return kp::test::failures!=0;
}
CPP
g++ "${flags[@]}" -Iinclude -Itests "$obj/main.cpp" tests/BoxStepTests.cpp "$obj/Frame-scalar.o" \
    build/src/libkinetica-physics.a -lpthread -o bin/box-scalar
KP_STEP_MEMORY=check bin/box-scalar
unset KP_STEP_MEMORY
for name in base 1 4 12; do
    mode=scalar
    if [[ $name == base ]]; then export KP_THREADS=1; mode=scalar0; else export KP_THREADS=$name; fi
    "bin/hash-$mode" 60 box3d-all >"$d/$name-M"
    test "$(wc -l < "$d/$name-M")" = 21
    if [[ $name != base ]]; then cmp "$d/base-M" "$d/$name-M"; fi
    for scene in rain1000 pyramid1000; do
        STRESS_PASS=verify STRESS_SCENE=$scene "bin/compare-$mode" realtime 1 --box3d --hertz=7.5 >"$d/$name-$scene.csv"
        if [[ $name != base ]]; then cmp "$d/base-$scene.csv" "$d/$name-$scene.csv"; fi
    done
    echo "$mode N=$KP_THREADS OK"
done
touch "$d/done"
