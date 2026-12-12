#!/usr/bin/env bash
# Отдельные приборы на тех же Release-библиотеках, что и программы измерения времени.
# На Linux-стенде запускать из корня проекта на ядрах сборки.
set -eu
if [ "$#" -ne 3 ]; then
    echo "usage: bash $0 libkinetica-physics.a libbox3d.a output-directory" >&2
    exit 2
fi
ours=$(realpath -e -- "$1")
box=$(realpath -e -- "$2")
mkdir -p -- "$3"
out=$(realpath -- "$3")
engines="$PWD/validation/engines"
studies="$PWD/validation/studies"
ref="${KP_BOX_REF:-$PWD/research/refs/box3d}"
cache=$(dirname "$(dirname "$box")")/CMakeCache.txt
extra=()
if [ -f "$cache" ] && grep -qx 'BOX3D_DOUBLE_PRECISION:BOOL=ON' "$cache"; then
    extra+=(-DBOX3D_DOUBLE_PRECISION)
fi
python3 "$studies/box3d_atom_source.py" "$engines" "$out/src" --prepared-counts
flags=(-std=c++17 -O3 -DNDEBUG -ffp-contract=off -DKP_ATOM_PREPARED_COUNTS "-I$engines")
g++ "${flags[@]}" "-I$PWD/include" "-I$PWD/src/dynamics/box_step" "$out/src/ours.cpp" "$ours" -lpthread -o "$out/ours.next"
g++ "${flags[@]}" "${extra[@]}" "-I$ref/include" "$out/src/box3d.cpp" "$box" -lpthread -o "$out/box.next"
g++ "${flags[@]}" "$studies/box3d_atom_wire_check.cpp" -o "$out/wire-check.next"
for bin in ours box wire-check; do mv -- "$out/$bin.next" "$out/$bin"; done
sha256sum "$out/ours" "$out/box" "$out/wire-check" "$out/src/ours.cpp" "$out/src/box3d.cpp" \
          "$engines"/Atom{Box3D,Kinetica,LiveKeys,StateStream}.h "$ours" "$box" >"$out/images.sha256"
