#!/usr/bin/env bash
# В дополнение к TRACE сохраняем позы без округления до четырёх десятичных знаков.
set -eu
export KP_THREADS=1 FRAMES=1200 TRACE=1
mkdir -p raw/precise
sha256sum -c --quiet results/sources.sha256
for scene in stack-pyr285 stack-pyr385 stack-pyr385-j; do
    export EDITOR_SCENE="$HOME/CODE/kp-scenes/$scene.txt"
    for engine in K N; do
        key="raw/precise/$scene-$engine"
        if test -s "$key.done"; then continue; fi
        export POSES_OUT="$key.poses"
        timeout 1800 "bin/$engine" realtime 8 >"$key.log"
        test "$(wc -l < "$POSES_OUT")" = "$FRAMES"
        sed -n '1p;600p;1200p' "$POSES_OUT" > "$key.frames"
        sha256sum "$POSES_OUT" "$key.frames" "$key.log" "bin/$engine" "$EDITOR_SCENE" > "$key.done"
        echo "$key" "$(date -Is)"
    done
done
touch raw/precise/DONE
