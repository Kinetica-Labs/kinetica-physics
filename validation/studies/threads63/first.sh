#!/usr/bin/env bash
# Linux x86-64. Первый кадр BoxStep должен оставлять режим процессора
# без изменений для последующих расчётов K на тех же потоках.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
unset KP_THREADS KP_STEP_MEMORY
d=raw/first-pool
mkdir -p "$d"
flags=(-O3 -std=c++17 -DNDEBUG -ffp-contract=off -Iinclude)
lib=build/src/libkinetica-physics.a
testcase=validation/studies/threads63/FirstPool.cpp
g++ "${flags[@]}" "$testcase" "$lib" -lpthread -o bin/first-pool
sha256sum bin/first-pool "$lib" >"$d/binaries"
for count in 120 121 128 249 255 256; do bin/first-pool "$count" | tee "$d/$count"; done

# Подменяем только точку входа первого прибора. Обычный main и отсутствие
# KP_THREADS оставляют исходный размер пула при вызове StateHash.
g++ "${flags[@]}" -Dmain=firstStep -c "$testcase" -o build/first.o
sed -e '/^int main(/i int firstStep(int,char**);' \
    -e '/^int main(/a\    char size[]="121"; char* args[]={nullptr,size}; if (firstStep(2,args)) return 1;' \
    validation/studies/StateHash.cpp >build/hash.cpp
g++ "${flags[@]}" -Ivalidation/studies build/{hash.cpp,first.o} build/examples/libkinetica-scenes.a "$lib" \
    -lpthread -o bin/after-first
sha256sum bin/after-first >>"$d/binaries"
bin/after-first 60 >"$d/after"
tail -n +2 "$d/after" | diff -u docs/reports/data/state-hash.txt -
touch "$d/done"
