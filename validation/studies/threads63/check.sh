#!/usr/bin/env bash
# Из корня сборки Release. Только проверки результата, без измерения цены кадра.
set -euo pipefail
out=${1:?каталог результатов}
base=${2:?каталог исходных хэшей и двух выгрузок verify}
mkdir -p "$out"
hash=build/validation/studies/study-state-hash
ours=build/validation/engines/compare-ours
sha256sum "$hash" "$ours" build/src/libkinetica-physics.a build/tests/unit-tests >"$out/binaries"
test "$(wc -l < "$base/box3d-all")" -eq 21
test "$(wc -l < docs/reports/data/state-hash.txt)" -eq 53
# Затирание рабочих блоков после каждого шага долгое. Независимый
# процесс выполняет эту проверку параллельно проверке хэшей.
KP_STEP_MEMORY=check stdbuf -oL build/tests/unit-tests >"$out/unit-check.log" &
wipe=$!
for mode in normal check; do
    unset KP_STEP_MEMORY
    if [[ $mode == check ]]; then export KP_STEP_MEMORY=check; fi
    for n in 1 4 12; do
        export KP_THREADS=$n
        d=$out/$mode-$n
        mkdir -p "$d"
        "$hash" 60 box3d >"$d/pyramid"
        diff -u docs/reports/data/state-hash-box3d.txt "$d/pyramid"
        "$hash" 60 box3d-all >"$d/M"
        diff -u "$base/box3d-all" "$d/M"
        "$hash" 60 >"$d/K"
        diff -u docs/reports/data/state-hash.txt "$d/K"
        wc -l "$d"/{K,M}
        if [[ $mode == normal ]]; then
            for scene in rain1000 pyramid1000; do
                STRESS_SCENE=$scene STRESS_PASS=verify "$ours" realtime 1 --box3d --hertz=7.5 >"$d/$scene.csv"
                cmp "$base/$scene.csv" "$d/$scene.csv"
            done
        fi
    done
    if [[ $mode == normal ]]; then
        build/tests/unit-tests >"$out/unit-normal.log"
        tail -1 "$out/unit-normal.log"
    fi
done
unset KP_STEP_MEMORY
KP_THREADS=4 ctest --test-dir build --output-on-failure >"$out/ctest.log"
tail -4 "$out/ctest.log"
wait "$wipe"
tail -1 "$out/unit-check.log"
python3 validation/code_metrics.py --check >"$out/metrics.log"
cat "$out/metrics.log"
sha256sum -c "$out/binaries"
