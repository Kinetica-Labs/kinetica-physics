#!/usr/bin/env bash
# Запускать из корня снимка под taskset -c 10 nice -n 19 ionice -c3.
set -eu
v=validation/studies/float63
exec 9>bin/dispatch.lock
flock -n 9 || exit 1
test "$(ionice -p $$)" = idle
test "$(ps -o ni= -p $$)" -eq 19
date -Is
mkdir -p results5
sha256sum -c --quiet results/sources.sha256
if test -f solver.sha256; then sha256sum -c --quiet solver.sha256; fi
python3 "$v/rounds.py" time time KNB
python3 "$v/extra.py"
python3 "$v/summarize.py" . > results5/timing.tmp
mv results5/timing.tmp results5/timing.json
date -Is
touch results5/timing.done
