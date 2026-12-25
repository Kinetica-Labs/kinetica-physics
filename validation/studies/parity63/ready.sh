#!/bin/bash
# Контроль прежнего прибора B-ready по TRACE. В нём нет FRAME_TIMES_OUT.
set -euo pipefail
export LC_ALL=C KP_THREADS=1 TRACE=1 FRAMES=600
mkdir -p raw/ready
sha256sum bin/B bin/B-ready
for scene in editor-scene heap-64; do
    export EDITOR_SCENE=kp-scenes-canon/$scene.txt
    sha256sum "$EDITOR_SCENE"
    for n in 4 32; do
        out=raw/ready/$scene-$n
        taskset -c 10,11,22,23 bin/B-ready "$n" "$((15*n/2))" "$((15*n))" >"$out.log"
        grep '^{"frame":' "$out.log" > "$out.trace"
        grep '^{"frame":' "raw/time/P9/$n/$scene/1/B/log" > "$out.ref"
        test "$(wc -l < "$out.trace")" = 600
        sha256sum "$out.trace" "$out.ref"
        if cmp -s "$out.trace" "$out.ref"; then echo "$out equal"; else
            paste "$out.trace" "$out.ref" | awk -F '\t' '$1!=$2 {if(!cnt++) print "first",NR-1}END{print "different",cnt}'
        fi
    done
done
