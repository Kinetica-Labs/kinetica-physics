#!/usr/bin/env bash
# Повторно читаем только тот кадр и пару частей, где зарегистрирован максимум.
set -eu
g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -Iinclude validation/studies/float63/Replay.cpp bin/base.a -lpthread -o bin/peaks
for f in raw/replay/*.mm; do
    key=${f%.mm}
    name=${key##*/}
    read -r frame peak a b i j < <(LC_ALL=C awk '$2>p{p=$2; row=$0} END{print row}' "$f")
    printf '%s %d %s ' "$name" "$frame" "$peak"
    sed -n "$((frame + 1))p" "$key.poses" | bin/peaks "$HOME/CODE/kp-scenes/${name%-*}.txt" "${name##*-}" "$a" "$b" "$i" "$j"
done
