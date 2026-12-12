#!/usr/bin/env bash
# Без хронометража. Уже собранные K, N, B и общая мерка из базовой библиотеки.
set -eu
export KP_THREADS=1 FRAMES=600 TRACE=1
mkdir -p raw/replay
g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Iinclude validation/studies/float63/Replay.cpp bin/base.a -lpthread -o bin/replay
for scene in editor-scene editor-bounded heap-8 heap-27 heap-64 heapb-27 heapb-64; do
    export EDITOR_SCENE="$HOME/CODE/kp-scenes/$scene.txt"
    for engine in K N B; do
        key="raw/replay/$scene-$engine"
        if test -s "$key.done"; then continue; fi
        export POSES_OUT="$key.poses"
        args=(realtime 8)
        if test "$engine" = B; then args=(32 240 480); fi
        timeout 600 "bin/$engine" "${args[@]}" >"$key.log"
        timeout 600 bin/replay "$EDITOR_SCENE" "$engine" <"$POSES_OUT" >"$key.mm"
        sha256sum "$POSES_OUT" "$key.mm" "$key.log" "bin/$engine" "$EDITOR_SCENE" >"$key.done"
        echo "$key"
    done
done
touch raw/replay/DONE
