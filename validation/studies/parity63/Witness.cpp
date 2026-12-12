// Свежая пара частей в позе KPSTATE1 до шага. Глубину проверяет полный SAT без GJK.
#include "../../engines/AtomStateStream.h"
#include "../../engines/bodies.h"
#include <collision/ContactPair.h>
#include <collision/narrowphase/Sat.h>
#include <math/StepMemory.h>
#include <cstdio>

namespace {
using namespace kp;

Body partAt(BoxSpec spec, int part, const atomstudy::Wire& state) {
    spec.at = {};
    spec.turn = {};
    auto body = BodyMaker{}(spec);
    const Transform pose{{state[0],state[1],state[2]}, {state[3],state[4],state[5],state[6]}};
    body.position = pose.point(body.position);
    body.orientation = pose.orientation * body.orientation;
    return body.part(part);
}

bool witness(const SceneSpec& scene, const atomstudy::Stream& tape, int frame, int i, int j, int p, int q) {
    const StepMemory scratch;
    const auto a = partAt(scene.boxes.at(i),p,tape.rows().at(i));
    const auto b = partAt(scene.boxes.at(j),q,tape.rows().at(j));
    const auto axis = findSeparatingAxis(*a.shape->hull(),a.pose(),*b.shape->hull(),b.pose());
    const auto pair = examineIncidentPair(a,b,0.02,kOnBoundary,nullptr,0.02);
    const int n = pair ? pair->manifold.count : 0;
    Real least = 1;
    if (n) for (const auto& point : pair->manifold.points) least = std::min(least,point.separation);
    const bool ok = frame == 97 ? axis.separation > 0.001 && least >= 0 :
        axis.separation < -0.0049 && n && least < 0 && least >= axis.separation - 1e-6;
    std::printf("%d,%d,%d,%d,%d,%.12g,%d,%.12g,%d\n",frame,i,j,p,q,1000*axis.separation,n,n ? 1000*least : 0,ok);
    return ok;
}
} // namespace

int main() {
    const auto scene = editorScene("../kp-scenes/heap-64.txt");
    atomstudy::Stream input(scene.boxes.size(),600,nullptr,"heap-64-box.kpstate");
    std::puts("frame,a,b,p,q,sat_mm,count,gap_mm,pass");
    int failures = 0;
    for (int f=0; f<600; ++f) {
        input.next([](size_t){return atomstudy::Wire{};});
        if (f==28) failures += !witness(scene,input,f,5,21,0,4);
        if (f==97) failures += !witness(scene,input,f,47,63,4,2);
    }
    input.finish();
    const char* data="raw/box3d-linux/2026-12-12/heap64-overlapping-parts/";
    const auto pair = editorScene((std::string(data)+"pair.scene.txt").c_str());
    atomstudy::Stream one(2,1,nullptr,(std::string(data)+"pair.kpstate").c_str());
    one.next([](size_t){return atomstudy::Wire{};});
    failures += !witness(pair,one,21,0,1,2,2);
    one.finish();
    return failures;
}
