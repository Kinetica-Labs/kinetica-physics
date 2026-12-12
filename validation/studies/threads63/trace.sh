#!/usr/bin/env bash
# Один хэш на кадр, 13 компонент позы и скорости каждого тела.
set -euo pipefail
export LC_ALL=C
unset KP_STEP_MEMORY
mkdir -p raw/equal
sha256sum --quiet -c raw/equal/input.sha256
for f in BENCH input/kp-scenes-canon/*.txt; do
    scene=$(basename "$f" .txt)
    unset KP_TOLERANCES EDITOR_SCENE
    export FRAMES=60
    if [[ $scene != BENCH ]]; then
        export EDITOR_SCENE="$f" KP_TOLERANCES="$f.tol"
        case "$scene" in
            *-j) export FRAMES=1200 ;;
            *) export FRAMES=120 ;;
        esac
    fi
    d=raw/equal/$scene
    mkdir -p "$d"
    KP_THREADS=1 bin/equal0 hash >"$d/base"
    test "$(wc -l < "$d/base")" -eq "$FRAMES"
    for t in 1 4 12; do
        KP_THREADS=$t bin/equal hash >"$d/$t"
        cmp "$d/base" "$d/$t"
    done
    echo "$scene $FRAMES"
done
sha256sum --quiet -c raw/equal/input.sha256
