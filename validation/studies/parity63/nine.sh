#!/bin/bash
# Отдельные деревья. Параллельно с измерениями P9 морфометрия без часов на маске сборки.
set -euo pipefail
v=validation/studies/parity63
test -f raw/linked-P9 || exit 1
export PYTHONPATH="$v"
if [[ "$1" = quality ]]; then
    (cd p9; python3 "$v/instrument.py" P9; cp bin/diag-P9 ../bin/)
    taskset -c 10,11,22,23 g++ -Ip9/include -Iengines -Ivalidation/engines -DKP_EQUAL_PRIVATE -O3 -DNDEBUG \
         -std=c++17 -ffp-contract=off "$v/Witness.cpp" bin/P9.a -lpthread -o bin/witness-P9
    bin/witness-P9 >raw/witness-P9.csv
    python3 -c 'import widths,measure
measure.CPU=10
for steps in [32,4]:
    for s in measure.WINDOW+measure.STACKS:
        widths.run("P9",s,steps)'
    CAPTURE_ONLY=1 python3 "$v/replay.py" P9
else
    python3 "$v/measure.py" time P9 32
    python3 "$v/measure.py" time P9 4
fi
