// Оракулы режима сравнения: свободный полёт и независимость одинаковых пар при упаковке в AVX2.
#include "Check.h"
#include "../src/dynamics/box_step/PacketOrder.h"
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

void packetDependencies() {
    constexpr int n = 24;
    boxstep::PacketOrder order(n);
    std::array<std::vector<int>, n> expected, actual;
    std::vector<std::pair<int,int>> ends;
    for (int i = 0; i < 320; ++i) {
        const int a = (i * 7 + i / n) % n;
        const int b = (i % 3 == 0) ? -1 : (a + 1 + i % (n - 1)) % n;
        ends.push_back({a,b});
        order.insert(i,a,b);
        expected[a].push_back(i);
        if (b >= 0) expected[b].push_back(i);
    }
    int full = 0;
    for (const auto& batch : order.batches) {
        std::array<bool,n> touched{};
        full += batch.count == 8;
        for (int k = 0; k < batch.count; ++k) {
            const int id = batch.contact[k];
            for (int b : {ends[id].first, ends[id].second}) if (b >= 0) {
                CHECK(!touched[b], "две записи скорости одного тела в пачке");
                touched[b] = true;
                actual[b].push_back(id);
            }
        }
    }
    CHECK(full > 0 && actual == expected, "порядок всех импульсов каждого тела");
}

}
void boxStepTests() { flight(); independentPairs(); release(); packetDependencies(); }
