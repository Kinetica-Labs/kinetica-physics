#!/bin/bash
set -euo pipefail
v=validation/studies/parity63
taskset -c 10,11,22,23 g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Ip9/include "$v/Properties.cpp" bin/P9.a -lpthread -o bin/properties
rc=0
for mode in default check; do
    if [[ "$mode" == check ]]; then export KP_STEP_MEMORY=check; fi
    bin/properties >raw/property-"$mode".csv || rc=1
done
cmp raw/property-{default,check}.csv
unset KP_STEP_MEMORY
taskset -c 10,11,22,23 g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Ip9/include \
    "$v/Properties.cpp" p9/src/collision/narrowphase/HullVsHullAlgorithm.cpp bin/P9.a -lpthread -o bin/scalar-test
bin/scalar-test >raw/property-scalar.csv || rc=1
cmp raw/property-{default,scalar}.csv
exit "$rc"
