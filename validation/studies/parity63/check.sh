#!/bin/bash
# Проверки на маске сборки. Для хэша меняется число рабочих потоков, не маска.
set -euo pipefail
name=$1
d=raw/check/$name
mkdir -p "$d"
export LC_ALL=C
hash=bin/hash-$name
unit=bin/unit-$name
mkdir -p bin
cp build/validation/studies/study-state-hash "$hash"
cp build/tests/unit-tests "$unit"
sha256sum "$hash" "$unit" > "$d/bin.sha256"
for n in 1 4 12 check; do
    export KP_THREADS=$n
    if [[ $n == check ]]; then export KP_THREADS=1 KP_STEP_MEMORY=check; fi
    "$hash" 60 box3d > "$d/M-$n"
    cat "$d/M-$n"
    cmp "$d/M-1" "$d/M-$n"
done
unset KP_STEP_MEMORY
"$unit" > "$d/unit.log" 2>&1
tail -4 "$d/unit.log"
for n in 1 4 12 check; do
    export KP_THREADS=$n
    if [[ $n == check ]]; then export KP_THREADS=1 KP_STEP_MEMORY=check; fi
    "$hash" 60 > "$d/K-$n"
    diff -u docs/reports/data/state-hash.txt "$d/K-$n"
done
sha256sum -c "$d/bin.sha256"
touch "$d/done"
