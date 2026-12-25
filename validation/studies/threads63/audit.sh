#!/usr/bin/env bash
# Из корня снимка. Для независимой проверки архива нужны только записи raw и файлы хэшей.
set -euo pipefail
out=raw/verified
v=validation/studies/threads63
for dir in pool equal first-pool scalar viewer reset probe verified race; do test -e "raw/$dir/done"; done
grep -hE 'проверок [0-9]+, отказов 0' raw/race/attempt-*.log
cmp raw/chain/hash raw/equal/heap-64/base
for i in 120 121 128 249 255 256; do grep -Eq "^contacts=$i .* wrong=0$" "raw/first-pool/$i"; done
for mode in normal check; do
    for n in 1 4 12; do
        d=$out/$mode-$n
        cmp "$d/K" docs/reports/data/state-hash.txt
        cmp "$d/M" raw/base/box3d-all
        cmp "$d/pyramid" docs/reports/data/state-hash-box3d.txt
        test "$(wc -l <"$d/K")" = 53
        test "$(wc -l <"$d/M")" = 21
        echo "$mode N=$n K53 M21 CI"
    done
    grep -E 'проверок [0-9]+, отказов 0' "$out/unit-$mode.log"
done
grep '100% tests passed' "$out/ctest.log"
for f in raw/equal/*/base; do
    case "$f" in
        */BENCH/base) count=60 ;;
        *-j/base) count=1200 ;;
        *) count=120 ;;
    esac
    test "$(wc -l <"$f")" = "$count"
    for n in 1 4 12; do cmp "$f" "${f%/*}/$n"; done
    echo "N=1/4/12 $f $(wc -l <"$f")"
done
test "$(find raw/equal -name base |wc -l)" = 17
for n in 1 4 12; do
    cmp raw/scalar/base-M raw/scalar/$n-M
    for scene in rain1000 pyramid1000; do
        cmp "raw/base/$scene.csv" "$out/normal-$n/$scene.csv"
        cmp "raw/scalar/base-$scene.csv" "raw/scalar/$n-$scene.csv"
    done
done
for n in 1 2 4 8 12 24; do
    cmp raw/pool/$n.csv raw/base/rain1000.csv
    cmp raw/pool/$n-M raw/base/box3d-all
    awk -F, -v n="$n" 'NR==2 {exit ($1!=0 || $2!=$3 || $4!=(n==1?0:n) || $5!=(n==1?0:960) || $2!=n*$5)}' "raw/pool/$n.counts"
    echo "N=$n $(tail -1 raw/pool/$n.counts)"
done
tail -n +2 raw/first-pool/after |diff -u docs/reports/data/state-hash.txt -
for mode in viewer verify; do
    for n in 1 4 12 default; do cmp "raw/viewer/$mode-base" "raw/viewer/$mode-$n"; done
done
for n in 1 8; do
    cmp raw/probe/$n.csv raw/base/rain1000.csv
    cmp raw/probe/$n-heap raw/equal/heap-64/base
done
grep -Fx 'pairs=0' raw/reset/before
grep -Fx 'pairs=1 (0,1)' raw/reset/after
cmp raw/standard/slope0.csv raw/standard/slope.csv
python3 "$v/standard.py"
python3 "$v/physics.py"
python3 "$v/summary.py" final
python3 "$v/landing.py" final
python3 "$v/solver_results.py" final
python3 "$v/phase_summary.py" diagnostic
python3 "$v/control.py" control
python3 "$v/solver_results.py" audit screen combined final diagnostic control
