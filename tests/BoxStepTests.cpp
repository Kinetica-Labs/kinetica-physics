// Оракулы режима сравнения: свободный полёт и независимость одинаковых пар при упаковке в AVX2.
#include "Check.h"
#include <world/World.h>
#include <cmath>

namespace {
using namespace kp;
World falling(int count, bool withFloor) {
    World world;
    world.realtime=world.box3d=true;
    world.soft.substeps=32, world.soft.contactHertz=240, world.soft.jointHertz=480;
    if (withFloor) world.addBody(Body::box({2,0.1,2},0,{0,-0.1,0}));
    Body b=Body::box({0.1,0.1,0.1},1000,{0,0.12,0});
    b.filter.group=1;
    b.linearMomentum={3,-4,1};
    b.angularMomentum={0.003,0.002,0};
    for (int i=0;i<count;++i) world.addBody(b);
    return world;
}
void flight() {
    auto world=falling(1,false);
    const auto initial=world.body(BodyId(0));
    const Real dt=Real(1)/60,h=dt/world.soft.substeps;
    world.step(dt);
    const auto& b=world.body(BodyId(0));
    const Vector3 p=initial.position+dt*initial.linearVelocity()+(0.5*dt*(dt+h))*world.gravity;
    CHECK((b.position-p).length()<1e-7,"свободный полёт, м %.9g",(b.position-p).length());
    CHECK((b.linearVelocity()-initial.linearVelocity()-dt*world.gravity).length()<2e-6,"импульс тяжести");
}
void independentPairs() {
    auto nine=falling(9,true), one=falling(1,true);
    for (int frame=0;frame<45;++frame) {
        one.step(Real(1)/60), nine.step(Real(1)/60);
        const auto& expected=one.body(BodyId(1));
        for (int i=1;i<=9;++i) {
            const auto& b=nine.body(BodyId(i));
            CHECK((b.position-expected.position).length()<1e-6,"упаковка, кадр %d, тело %d",frame,i);
            CHECK((b.linearVelocity()-expected.linearVelocity()).length()<1e-5,"скорость пачки, кадр %d",frame);
        }
    }
}
void release() {
    auto w=falling(1,true);
    for (int i=0;i<30;++i) w.step(Real(1)/60);
    auto& b=w.body(BodyId(1));
    b.position.y+=1;
    b.linearMomentum={};
    w.gravity={};
    w.step(Real(1)/60);
    CHECK(b.linearMomentum.dot(b.linearMomentum)==0,"разомкнувшаяся пара получила импульс");
}
void oneIncidentFace() {
    const auto floor = Body::box({2, 0.1, 2}, 0, {0, -0.1, 0});
    const auto plate = Body::box({0.05, 0.006, 0.03}, 800, {0, 0.008, 0});
    for (bool reversed : {false, true}) {
        const auto& a = reversed ? plate : floor;
        const auto& b = reversed ? floor : plate;
        const auto patch = examineIncidentPair(a, b, 0.02, kOnBoundary, nullptr, 0.02);
        CHECK(patch && patch->manifold.count == 4, "обращённая грань тонкой пластины");
        if (patch) for (const auto& p : patch->manifold.points)
            CHECK(kp::abs(p.separation - 0.002) < 1e-10, "зазор нижней грани, м %.12g", p.separation);
    }
}
}
void boxStepTests() { flight(); independentPairs(); release(); oneIncidentFace(); }
