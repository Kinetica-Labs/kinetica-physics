#!/usr/bin/env bash
# Попеременные круги на Linux-стенде, как win_rounds.ps1: M — новая сборка, O — прежняя, B — Box3D.
# lin_rounds.sh КАТАЛОГ_ВЫВОДА M_BIN O_BIN B_BIN [кругов]. Файлы «круг-сцена-потоки-движок.frames» сводит win_rounds.py.
# Ядра 0–11 физические, 12–23 их соседи по HT: 1 поток — ядро 4, 8 — ядра 0–7, 12 — ядра 0–11.
set -u
out=$1 M=$2 O=$3 B=$4 rounds=${5:-6}
mkdir -p "$out"
declare -A cpus=([1]=4 [8]=0-7 [12]=0-11)
scenes=("rain1000:RAIN=1000 FRAMES=300" "bench14:BENCH=14" "flying1000:RAIN=1000 FRAMES=300 RAIN_SPEED=3")
for r in $(seq 1 "$rounds"); do
  for item in "${scenes[@]}"; do
    name=${item%%:*} env_=${item#*:}
    for t in 1 8 12; do
      order="M O B"; (( r % 2 == 0 )) && order="B O M"
      for e in $order; do
        file="$out/$r-$name-$t-$e"
        case $e in
          M) cmd=("$M" realtime 32 --box3d) ;;
          O) cmd=("$O" realtime 32 --box3d) ;;
          B) cmd=("$B" 32 240 480) ;;
        esac
        env $env_ KP_THREADS=$t FRAME_TIMES_OUT="$file.frames" taskset -c "${cpus[$t]}" "${cmd[@]}" > "$file.out" 2>&1
      done
    done
  done
done
echo DONE > "$out/done.txt"
