#!/usr/bin/env bash
# В input/ лежат validation/engines и kp-scenes-canon из d971ad1,
# в input/base/include — заголовки исходной библиотеки 9b2a28c.
set -euo pipefail
test "$(g++ -dumpfullversion)" = 11.4.0
test "$(taskset -pc $$ | awk '{print $NF}')" = '10,11,22,23' || grep -q '10-11,22-23' /proc/self/status
mkdir -p bin raw/equal
engines=input/validation/engines
# Один и тот же адаптер M для обоих снимков. В d971ad1 были жёстко заданы
# 32 подшага, 240/480 Гц и один поток. Путь проверки не вызывает benchmark.
sed -e '/^int main(/,$d' -e 's/substeps = 32;/substeps = 4;/' \
    -e 's/contactHertz = 240;/contactHertz = 30;/' -e 's/jointHertz = 480;/jointHertz = 60;/' \
    "$engines/equal_ours.cpp" >build/equal4.cpp
cat >>build/equal4.cpp <<'CPP'
int main(int argc,char** argv) {
    if (argc!=2 || !std::getenv("KP_THREADS") || !std::getenv("FRAMES")) return 2;
    const int threads=std::atoi(std::getenv("KP_THREADS"));
    const int frames=std::atoi(std::getenv("FRAMES"));
    if (threads<1 || frames<1) return 2;
    kp::WorkerPool::shared().resize(threads);
    const auto* path=std::getenv("EDITOR_SCENE");
    if (path && !std::getenv("KP_TOLERANCES")) return 2;
    const auto scene=path ? editorScene(path) : pyramid3d(14);
    if (std::string(argv[1])=="hash") {
        simulate(scene,[&](const Step& step,const Read& read) {
            for (int i=0;i<frames;++i) {
                step(1.0/60);
                std::uint64_t hash=14695981039346656037ull;
                absorb(hash,read());
                std::printf("%d,%016llx\n",i,static_cast<unsigned long long>(hash));
            }
        });
    } else if (std::string(argv[1])=="time") benchmark("kinetica realtime 4 --box3d",simulate,scene,frames);
    else return 2;
}
CPP
flags=(-O3 -DNDEBUG -std=c++17 -ffp-contract=off -DKP_EQUAL_MODE -DKP_EQUAL_PRIVATE -I"$engines")
g++ "${flags[@]}" -Iinput/base/include build/equal4.cpp bin/M0.a -lpthread -o bin/equal0
g++ "${flags[@]}" -Iinclude build/equal4.cpp build/src/libkinetica-physics.a -lpthread -o bin/equal
sha256sum bin/{equal0,equal,B} build/equal4.cpp "$engines"/{CanonicalBody.h,common.h,equal_ours.cpp} input/kp-scenes-canon/* >raw/equal/input.sha256
