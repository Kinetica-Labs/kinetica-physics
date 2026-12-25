#!/bin/bash
# Отдельные библиотеки одного снимка для исследования нисходящего удара и размеров листьев.
set -euo pipefail
v=validation/studies/parity63
cpu=(nice -n 19 ionice -c3 taskset -c 10,11,22,23)
cpp=("${cpu[@]}" g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -DKP_EQUAL_PRIVATE -Iengines -Iinclude)
"${cpp[@]}" -c "$v/Landing.cpp" -o build/Landing.o
for m in P0 P1; do
    "${cpp[@]}" build/Landing.o "bin/$m.a" -lpthread -o "bin/landing-$m"
    for poses in P0 P1 B; do
        "bin/landing-$m" <"raw/quality/$poses/32/heap-27/poses" >"raw/landing-$m-$poses.csv"
    done
done

step=src/dynamics/box_step
"${cpp[@]}" -I"$step" -c build/ShapePairs-P3.cpp -o build/ShapePairs.cpp.o
cp bin/P1.a bin/P3.a
ar rcs bin/P3.a build/ShapePairs.cpp.o
"${cpp[@]}" -DKP_EQUAL_MODE build/parity.cpp bin/P3.a -lpthread -o bin/P3
sha256sum bin/P3 bin/P3.a build/ShapePairs-P3.cpp >raw/P3.sha256
python3 "$v/instrument.py" P3
python3 "$v/measure.py" quality P3 32 heap-27 heap-64 heap-8 editor-scene stack-pyr385-j
CAPTURE_ONLY=1 python3 "$v/replay.py" P3
python3 "$v/replay.py" P3
