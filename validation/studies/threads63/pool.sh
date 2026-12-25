#!/usr/bin/env bash
# Внешний счётчик вызовов на том же объектном файле compare-ours.
set -euo pipefail
mkdir -p raw/pool
symbol=$(nm build/src/libkinetica-physics.a | awk '$2=="T" && $3~/WorkerPool3run/ {print $3}')
workers=$(nm build/src/libkinetica-physics.a | awk '$2=="T" && $3~/WorkerPool10runWorkers/ {print $3}')
[[ -n $workers && $workers != *$'\n'* ]]
[[ -n $symbol && $symbol != *$'\n'* ]]
g++ -Iinclude "-DKP_WORKERS=\"$workers\"" -O3 -DNDEBUG -std=c++17 -ffp-contract=off "-DKP_RUN=\"$symbol\"" \
    validation/studies/threads63/PoolCheck.cpp build/validation/engines/CMakeFiles/compare-ours.dir/ours.cpp.o \
    -Wl,--wrap="$symbol" -Wl,--wrap="$workers" build/src/libkinetica-physics.a -lpthread -o bin/pool
sha256sum bin/pool build/src/libkinetica-physics.a >raw/pool/sha256
for n in 1 2 4 8 12 24; do
    KP_THREADS=$n STRESS_PASS=verify STRESS_SCENE=rain1000 bin/pool realtime 1 --box3d --hertz=7.5 \
        >raw/pool/$n.csv 2>raw/pool/$n.counts
    cmp raw/base/rain1000.csv raw/pool/$n.csv
    echo "N=$n"
    cat raw/pool/$n.counts
    awk -F, -v n="$n" 'NR==2 {exit ($1!=0 || $2!=$3 || $4!=(n==1?0:n) || $5!=(n==1?0:960) || $2!=n*$5)}' "raw/pool/$n.counts"
    KP_THREADS=$n build/validation/studies/study-state-hash 60 box3d-all >raw/pool/$n-M
    cmp raw/base/box3d-all raw/pool/$n-M
done
