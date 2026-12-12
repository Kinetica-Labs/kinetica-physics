#!/usr/bin/env bash
# Контрпример к варианту 8a348db. Отдельный объектный файл, библиотеку не меняем.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
d=raw/reset
mkdir -p "$d"
lib=build/src/libkinetica-physics.a
src=src/dynamics/box_step/ShapeTree.cpp
sed 's/if (marked) node.moved|=/if (marked) node.moved=/' "$src" >"$d/Overwrite.cpp"
grep -q 'if (marked) node.moved=' "$d/Overwrite.cpp"
flags=(-O3 -DNDEBUG -std=c++17 -ffp-contract=off -Iinclude -Isrc/dynamics/box_step)
source_file=validation/studies/threads63/TreeReset.cpp
g++ "${flags[@]}" "$source_file" "$d/Overwrite.cpp" "$lib" -lpthread -o bin/reset-before
g++ "${flags[@]}" "$source_file" "$lib" -lpthread -o bin/reset-after
sha256sum "$src" "$source_file" "$d/Overwrite.cpp" "$lib" bin/reset-{before,after} >"$d/binaries"
status=0
bin/reset-before >"$d/before" || status=$?
test "$status" = 1
bin/reset-after >"$d/after"
cat "$d"/{before,after}
touch "$d/done"
