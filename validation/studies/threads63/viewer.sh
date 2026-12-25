#!/usr/bin/env bash
# Сцена окна с настройками окна и с настройками verify. Без OpenGL, время не читаем.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
grep -q '10-11,22-23' /proc/self/status
out=raw/viewer
mkdir -p "$out"
study=validation/studies/threads63
# Таблица всех сцен ссылается на hull_events::build. Берём из заголовка
# часть до панели ImGui. Код сцены 44 и самого шага остаётся исходным.
cp viewer/Scenes.cpp build/Scenes.cpp
sed -e '/^#include <imgui.h>/d' -e '/^inline ImVec2 panelOrigin/,$d' viewer/HullEventsScene.h >build/HullEventsScene.h
echo '}' >>build/HullEventsScene.h
build_view() {
    g++ -std=c++17 -O3 -DNDEBUG -ffp-contract=off -I"$1" -Iviewer "$study/ViewerCheck.cpp" \
        viewer/{Viewer,ImpulseTool}.cpp build/Scenes.cpp examples/scenes/{StandardScenes,ExactScenes}.cpp \
        "$2" -lpthread -o "$3"
}
build_view input/base/include bin/M0.a bin/viewer0
build_view include build/src/libkinetica-physics.a bin/viewer-check
sha256sum bin/{viewer0,viewer-check,M0.a} build/src/libkinetica-physics.a viewer/{Viewer,Scenes,ImpulseTool}.cpp >"$out/sha256"
unset KP_THREADS
for mode in viewer verify; do
    KP_THREADS=1 bin/viewer0 "$mode" >"$out/$mode-base"
    for n in 1 4 12 default; do
        if [[ $n == default ]]; then unset KP_THREADS; else export KP_THREADS=$n; fi
        bin/viewer-check "$mode" >"$out/$mode-$n"
        cmp "$out/$mode-base" "$out/$mode-$n"
    done
done
awk -F, 'NR>1 {print $1 "," $12 "," $15}' raw/base/rain1000.csv >"$out/stress"
diff -u "$out/stress" "$out/verify-base"
touch "$out/done"
