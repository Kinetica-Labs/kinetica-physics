#!/usr/bin/env bash
# Отдельная проверка гонок. Библиотека для замеров остаётся в build/src.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
d=raw/race
mkdir -p "$d"
flags=(-std=c++17 -O1 -g1 -DNDEBUG -ffp-contract=off -fno-omit-frame-pointer -fsanitize=thread -fno-pie -no-pie)
cat >"$d/main.cpp" <<'CPP'
#include "Check.h"
void boxStepParallelTests();
int main() {
    boxStepParallelTests();
    std::printf("проверок %d, отказов %d\n",kp::test::checks,kp::test::failures);
    return kp::test::failures!=0;
}
CPP
cmake -S . -B build/race -DKP_GPU=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE="${flags[*]}" >"$d/configure.log"
cmake --build build/race --target kinetica-physics -j 4 >"$d/build.log"
g++ "${flags[@]}" -Iinclude -Itests "$d/main.cpp" tests/BoxStepTests.cpp \
    build/race/src/libkinetica-physics.a -lpthread -o bin/race
sha256sum build/race/src/libkinetica-physics.a bin/race >"$d/binaries"
cp build/race/src/CMakeFiles/kinetica-physics.dir/flags.make "$d/"
# При конфликте размещения теневой памяти до main разрешён новый
# старт процесса. Любое сообщение о гонке сразу прерывает проверку.
for attempt in {1..12}; do
    out="$d/attempt-$attempt.log"
    if TSAN_OPTIONS=halt_on_error=1 bin/race >"$out" 2>&1; then
        cat "$out"
        touch "$d/done"
        exit 0
    fi
    head -8 "$out"
    grep -q '^FATAL: ThreadSanitizer: unexpected memory mapping' "$out" || exit 1
done
exit 2
