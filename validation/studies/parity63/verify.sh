#!/bin/bash
# Полная сборка варианта в отдельном дереве. Чистые часы остаются на 8/20 у measure.py.
set -euo pipefail
name=${1:-P6}
v=validation/studies/parity63
mask=10,11,22,23
export LC_ALL=C KP_THREADS=1
taskset -c "$mask" cmake -B build -DCMAKE_BUILD_TYPE=Release -DKP_GPU=OFF
taskset -c "$mask" cmake --build build --target unit-tests study-state-hash study-case-table study-standard-scenes -j 4
bash "$v/build.sh" ${name} >raw/${name}.build
cp build/src/libkinetica-physics.a bin/${name}.a
cp bin/${name} bin/${name}.a ../bin/
cp raw/${name}.* ../raw/
touch ../raw/linked-${name}
taskset -c "$mask" bash "$v/check.sh" ${name}
cmp raw/check/${name}/M-1 docs/reports/data/state-hash-box3d.txt
taskset -c "$mask" cmake --build build -j 4 >raw/all.log 2>&1
taskset -c "$mask" ctest --test-dir build --output-on-failure >raw/ctest.log 2>&1 || echo $? >raw/ctest.rc
mkdir -p raw/case-temp
TMPDIR="$PWD/raw/case-temp" KP_THREADS=4 taskset -c "$mask" python3 validation/case_table.py --check >raw/case.log 2>&1 || echo $? >raw/case.rc
KP_REALTIME=1 taskset -c "$mask" build/validation/studies/study-standard-scenes raw/standard-K.jsonl 600 >raw/standard-K.log
touch raw/verified
