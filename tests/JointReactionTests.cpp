#include "Check.h"
#include <world/World.h>

#include <cstdio>

// Реакции сочленений (World::reaction) против статики: тело на сочленении стоит, значит сочленение держит его вес, а
// момента вокруг центра масс тела нет. Допуск — 1 % веса (как testPhysicsJointReaction редактора), записан до прогона.
using namespace kp;

namespace {
constexpr Real kFrame = Real(1) / 60, kShare = Real(0.01);

struct Mode {
    const char* name;
    bool realtime, box3d;
};
constexpr Mode kSoft{"K", true, false}, kBox{"M", true, true}, kExact{"точный", false, false};

void setMode(World& world, Mode mode) { world.realtime = mode.realtime, world.box3d = mode.box3d; }
Real weightOf(const World& world, BodyId body) { return -world.gravity.y / world.body(body).mass.inverseMass; }
void run(World& world, int frames = 60) {
    for (int i = 0; i < frames; ++i) world.step(kFrame);
}

void checkForce(const JointReaction& r, Vector3 force, Vector3 torque, Real scale, const char* what, Mode mode) {
    CHECK(r.known, "%s, %s: реакция неизвестна", what, mode.name);
    if (!r.known) return;
    const Vector3 f = (1 / r.duration) * r.impulse, t = (1 / r.duration) * r.angularImpulse;
    CHECK((f - force).length() <= kShare * scale, "%s, %s: сила (%.4f %.4f %.4f), ждали (%.4f %.4f %.4f)", what, mode.name, f.x, f.y,
          f.z, force.x, force.y, force.z);
    CHECK((t - torque).length() <= kShare * scale, "%s, %s: момент (%.4f %.4f %.4f), ждали (%.4f %.4f %.4f)", what, mode.name, t.x,
          t.y, t.z, torque.x, torque.y, torque.z);
}

// Шар 4,19 кг висит на 1 м ниже точки (0, 2, 0); тело a сочленения — груз: сила на него m g вверх, момента нет.
template <class Attach> void hangingLoad(Mode mode, const char* what, Attach attach) {
    World world;
    setMode(world, mode);
    const BodyId anchor = world.addBody(Body{});
    const BodyId load = world.addBody(Body::sphere(Real(0.05), 8000, {0, 1, 0}));
    attach(world, load, anchor);
    run(world);
    const Real weight = weightOf(world, load);
    checkForce(reaction(world, 0), {0, weight, 0}, {}, weight, what, mode);
}

// Тело a — опора с центром в (1, 2, 0), груз — b: сила на опору −m g, момент вокруг её центра r × F = (0, 0, m g · 1 м).
void loadOnB(Mode mode) {
    World world;
    setMode(world, mode);
    Body support;
    support.position = {1, 2, 0};
    const BodyId anchor = world.addBody(support);
    const BodyId load = world.addBody(Body::sphere(Real(0.05), 8000, {0, 1, 0}));
    addBallJoint(world, anchor, load, {0, 2, 0});
    run(world);
    const Real weight = weightOf(world, load);
    checkForce(reaction(world, 0), {0, -weight, 0}, {0, 0, weight}, weight, "шаровое, груз — b", mode);
}

// Консоль: куб 4 кг с центром в 0,5 м от сварки. Сила на куб m g вверх, момент вокруг его центра — ноль: момент сварки
// m g · 0,5 м гасит плечо силы. Без вклада запертых поворотов (или с неверным плечом) момент был бы m g · 0,5 м.
void cantilever(Mode mode) {
    World world;
    setMode(world, mode);
    const BodyId anchor = world.addBody(Body{});
    const BodyId arm = world.addBody(Body::box({Real(0.1), Real(0.1), Real(0.1)}, 500, {Real(0.5), 2, 0}));
    addWeld(world, arm, anchor, {0, 2, 0});
    run(world);
    const Real weight = weightOf(world, arm);
    checkForce(reaction(world, 0), {0, weight, 0}, {}, weight * Real(0.5), "консоль на сварке", mode);
}

// Привод скорости «ноль» держит плечо 0,5 м горизонтально: по свободе на тело b — момент m g · 0,5 м вокруг +z; на опору a —
// сила −m g в оси шарнира и момент −m g · 0,5 м.
void motorHoldsArm(Mode mode) {
    World world;
    setMode(world, mode);
    Body support;
    support.position = {0, 2, 0};
    const BodyId anchor = world.addBody(support);
    const BodyId arm = world.addBody(Body::box({Real(0.1), Real(0.1), Real(0.1)}, 500, {Real(0.5), 2, 0}));
    HingeJoint& hinge = addHinge(world, anchor, arm, {0, 2, 0}, {0, 0, 1});
    hinge.holdSpeed = true, hinge.driveSpeed = 0, hinge.driveStrength = 100;
    run(world);
    const Real weight = weightOf(world, arm), torque = weight * Real(0.5);
    const JointReaction r = reaction(world, 0);
    checkForce(r, {0, -weight, 0}, {0, 0, -torque}, torque, "привод держит плечо", mode);
    CHECK_NEAR(r.freedomImpulse / r.duration, torque, kShare * torque);
}

// Постоянный момент привода τ = 0,5 Н·м на шар, сидящий на оси: опора a держит вес шара (сила −m g) и получает момент −τ, по
// свободе на тело b — τ.
void driveForceReaction(Mode mode) {
    World world;
    setMode(world, mode);
    Body support;
    support.position = {0, 2, 0};
    const BodyId anchor = world.addBody(support);
    const BodyId wheel = world.addBody(Body::sphere(Real(0.1), 1000, {0, 2, 0}));
    addHinge(world, anchor, wheel, {0, 2, 0}, {0, 0, 1}).driveForce = Real(0.5);
    run(world);
    const Real weight = weightOf(world, wheel);
    const JointReaction r = reaction(world, 0);
    CHECK(r.known, "постоянный привод, %s: реакция неизвестна", mode.name);
    if (!r.known) return;
    CHECK(((1 / r.duration) * r.impulse - Vector3{0, -weight, 0}).length() <= kShare * weight, "постоянный привод, %s: сила %.4f Н",
          mode.name, double(r.impulse.y / r.duration));
    CHECK(((1 / r.duration) * r.angularImpulse - Vector3{0, 0, Real(-0.5)}).length() <= kShare * Real(0.5),
          "постоянный привод, %s: момент на опору %.4f Н·м", mode.name, double(r.angularImpulse.z / r.duration));
    CHECK_NEAR(r.freedomImpulse / r.duration, Real(0.5), kShare * Real(0.5));
}

void exactIsUnknown() {
    World world;
    setMode(world, kExact);
    const BodyId anchor = world.addBody(Body{});
    const BodyId load = world.addBody(Body::sphere(Real(0.05), 8000, {0, 1, 0}));
    addBallJoint(world, load, anchor, {0, 2, 0});
    run(world, 2);
    CHECK(!reaction(world, 0).known, "точный шаг реакцию не считает: known обязано быть false");
}

} // namespace

void jointReactionTests() {
    for (const Mode mode : {kSoft, kBox}) {
        hangingLoad(mode, "шаровое", [](World& w, BodyId load, BodyId anchor) { addBallJoint(w, load, anchor, {0, 2, 0}); });
        hangingLoad(mode, "шарнир", [](World& w, BodyId load, BodyId anchor) { addHinge(w, load, anchor, {0, 2, 0}, {0, 0, 1}); });
        hangingLoad(mode, "сварка", [](World& w, BodyId load, BodyId anchor) { addWeld(w, load, anchor, {0, 2, 0}); });
        loadOnB(mode);
        cantilever(mode);
        motorHoldsArm(mode);
    }
    for (const Mode mode : {kSoft, kBox}) driveForceReaction(mode);
    exactIsUnknown();
}
