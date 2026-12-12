#!/bin/bash
# Контроль на каждой базе остаётся неизменённым study-standard-scenes. Эта копия вызывает M явно.
set -euo pipefail
cd p9
export KP_REALTIME=1 KP_THREADS=1
sed '/world.realtime =/a\        world.box3d = true;\n        world.soft.substeps = 32;\n        world.soft.contactHertz = 240;\n        world.soft.jointHertz = 480;' \
    validation/studies/StandardScenes.cpp >build/StandardM.cpp
taskset -c 10,11,22,23 g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Iinclude -Ivalidation/studies build/StandardM.cpp \
    build/examples/libkinetica-scenes.a bin/P9.a -lpthread -o bin/standard-M
sha256sum build/StandardM.cpp bin/standard-M >raw/standard-M.sha256
taskset -c 10,11,22,23 bin/standard-M raw/standard-M.jsonl 600 >raw/standard-M.log
