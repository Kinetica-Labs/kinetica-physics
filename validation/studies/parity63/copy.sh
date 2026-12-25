#!/bin/bash
# Сравнение двух реализаций добавления пустой пары. База P0 не содержит опытов P1…P3.
set -euo pipefail
v=validation/studies/parity63
cpp=(nice -n 19 ionice -c3 taskset -c 10,11,22,23 g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Iengines -Iinclude)
"${cpp[@]}" -Isrc/dynamics/box_step -c build/ShapePairs-P4.cpp -o build/ShapePairs.cpp.o
objdump -drC build/ShapePairs.cpp.o >raw/p4-disassembly.txt
cp bin/P0.a bin/P4.a
ar rcs bin/P4.a build/ShapePairs.cpp.o
"${cpp[@]}" -DKP_EQUAL_PRIVATE -DKP_EQUAL_MODE build/parity.cpp bin/P4.a -lpthread -o bin/P4
sha256sum bin/P4 bin/P4.a build/ShapePairs-P4.cpp >raw/P4.sha256
(cd p0r/build/tests; sed 's@-o unit-tests  ../src/libkinetica-physics.a@-o ../../../bin/unit-P4 ../../../bin/P4.a@' CMakeFiles/unit-tests.dir/link.txt | bash)
KP_THREADS=1 bin/unit-P4 >raw/P4.unit 2>&1
python3 "$v/instrument.py" P4
python3 "$v/identical.py" P4 P0
CAPTURE_ONLY=1 python3 "$v/replay.py" P4
RUN_GROUP=copy python3 "$v/replay.py" P0 P4
