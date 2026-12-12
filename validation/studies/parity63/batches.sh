#!/bin/bash
# Каждый блок запускается независимо. Секундомер программ защищает одна блокировка CPU8.
set -euo pipefail
v=validation/studies/parity63
export PYTHONPATH="$v"
function ready() {
    until test -e "$1"; do
        if ((SECONDS>7200)); then echo "Не дождались $1" >&2; exit 1; fi
        sleep 8
    done
}
function checkSources() {
    local src="$1"
    (cd "$src"; sha256sum --quiet -c "../raw/source-$src.sha256")
    test "$(sha256sum "$src/src/dynamics/box_step/Wide.cpp"|cut -d' ' -f1)" = f710992452b92d01254a61d8a80abb8dd80808c588136d8c4d67236c6c68fa58
}
ready raw/linked-T2
checkSources t2
sha256sum --quiet -c raw/T2.sha256
if [[ "$1" = qualityT2 ]]; then
    python3 -c 'import widths,measure
measure.CPU=10
for steps in (32,4):
    for s in measure.WINDOW+measure.STACKS:
        widths.run("T2",s,steps)'
    exit 0
fi
ready raw/linked-P9
checkSources p9
sha256sum --quiet -c raw/P9.sha256
case "$1" in
    time9)
        sha256sum bin/{T2,P9,B,depth} {p9,t2}/build/src/CMakeFiles/kinetica-physics.dir/dynamics/box_step/Wide.cpp.o >raw/clock.sha256
        cmp {p9,t2}/build/src/CMakeFiles/kinetica-physics.dir/dynamics/box_step/Wide.cpp.o
        bash "$v/nine.sh" time
        sha256sum -c raw/clock.sha256 ;;
    quality9) bash "$v/nine.sh" quality ;;
    stages9) ready bin/diag-P9; python3 "$v/natural.py" ;;
    fine9)
        ready bin/diag-P9
        (cd p9; python3 "$v/profile9.py"; cp bin/fine-P9 ../bin/)
        RUN_GROUP=control9 NO_CLOCK=1 python3 "$v/replay.py" P9
        RUN_GROUP=fine9 python3 "$v/replay.py" P9 B ;;
    prop9)
        bash "$v/properties.sh"
        for mode in wide scalar; do
            sources=()
            if [[ "$mode" = scalar ]]; then sources=(p9/src/collision/narrowphase/HullVsHullAlgorithm.cpp); fi
            taskset -c 10,11,22,23 g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Ip9/include \
                "$v/HullStress.cpp" "${sources[@]}" bin/P9.a -lpthread -o bin/hull-$mode
            bin/hull-$mode >raw/hull-$mode.csv
        done
        cmp raw/hull-{wide,scalar}.csv ;;
    stand9) bash "$v/standard.sh" ;;
    *) exit 2 ;;
esac
