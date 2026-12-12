#!/bin/bash
# Новая реализация Wide.cpp на неизменённом P0. Затем повтор той же пятёрки с чередованием.
set -euo pipefail
v=validation/studies/parity63
cpp=(nice -n 19 ionice -c3 taskset -c 10,11,22,23 g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Iengines -Iinclude)
"${cpp[@]}" -Isrc/dynamics/box_step -mavx2 -fno-math-errno -c build/Wide-T1.cpp -o build/Wide.cpp.o
cp bin/P0.a bin/T1.a
ar rcs bin/T1.a build/Wide.cpp.o
"${cpp[@]}" -DKP_EQUAL_PRIVATE -DKP_EQUAL_MODE build/parity.cpp bin/T1.a -lpthread -o bin/T1
sha256sum bin/T1 bin/T1.a build/{Wide-T1.cpp,Wide.cpp.o} >raw/T1.sha256
python3 "$v/measure.py" time T1 32 heap-64 stack-pyr385-j
