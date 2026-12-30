#include "Check.hpp"
#include "TestWorld.hpp"
#include "world/World.hpp"
#include "world/WorldJoints.hpp"

// Реакции сочленений (World::reaction) против статики: тело на сочленении стоит, значит сочленение держит его вес, а
// момента вокруг центра масс тела нет. Допуск — 1 % веса (как testPhysicsJointReaction редактора), записан до прогона.
using namespace kp;
using namespace kp::test;

namespace {
constexpr Real kShare = Real(0.01);

struct Mode {
    const char* name;
    StepMethod method;
};
constexpr Mode kRealtime{"основной", StepMethod::Realtime}, kExact{"точный", StepMethod::Exact};

void setMode(World& world, Mode mode) { world.method = mode.method; }
Real weightOf(const World& world, BodyId body) { return -world.gravity.y / world.body(body).mass.inverseMass; }
void checkForce(const JointReaction& r, Vector3 force, Vector3 torque, Real scale, const char* what, Mode mode) {
    CHECK(r.known, "%s, %s: реакция неизвестна", what, mode.name);
    if (!r.known) return;
    const Vector3 f = (1 / r.duration) * r.impulse, t = (1 / r.duration) * r.angularImpulse;
    CHECK((f - force).length() <= kShare * scale, "%s, %s: сила (%.4f %.4f %.4f), ждали (%.4f %.4f %.4f)", what,
          mode.name, f.x, f.y, f.z, force.x, force.y, force.z);
    CHECK((t - torque).length() <= kShare * scale, "%s, %s: момент (%.4f %.4f %.4f), ждали (%.4f %.4f %.4f)", what,
          mode.name, t.x, t.y, t.z, torque.x, torque.y, torque.z);
}

// Шар 4,19 кг висит на 1 м ниже точки (0, 2, 0); тело a сочленения — груз: сила на него m g вверх, момента нет.
template<class Attach> void hangingLoad(Mode mode, const char* what, Attach attach) {
    World world;
    setMode(world, mode);
    const BodyId anchor = world.addBody(Body{});
    const BodyId load = world.addBody(Body::sphere(Real(0.05), 8000, {0, 1, 0}));
    attach(world, load, anchor);
    run(world, 60);
    const Real weight = weightOf(world, load);
    checkForce(reaction(world, 0), {0, weight, 0}, {}, weight, what, mode);
}

// Тело a — опора с центром в (1, 2, 0), груз — b: сила на опору −m g, момент вокруг её центра r × F = (0, 0, m g · 1
// м).
void loadOnB(Mode mode) {
    World world;
    setMode(world, mode);
    Body support;
    support.position = {1, 2, 0};
    const BodyId anchor = world.addBody(support);
    const BodyId load = world.addBody(Body::sphere(Real(0.05), 8000, {0, 1, 0}));
    addBallJoint(world, anchor, load, {0, 2, 0});
    run(world, 60);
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
    run(world, 60);
    const Real weight = weightOf(world, arm);
    checkForce(reaction(world, 0), {0, weight, 0}, {}, weight * Real(0.5), "консоль на сварке", mode);
}

// Привод скорости «ноль» держит плечо 0,5 м горизонтально: по свободе на тело b — момент m g · 0,5 м вокруг +z; на
// опору a — сила −m g в оси шарнира и момент −m g · 0,5 м.
void motorHoldsArm(Mode mode) {
    World world;
    setMode(world, mode);
    Body support;
    support.position = {0, 2, 0};
    const BodyId anchor = world.addBody(support);
    const BodyId arm = world.addBody(Body::box({Real(0.1), Real(0.1), Real(0.1)}, 500, {Real(0.5), 2, 0}));
    HingeJoint& hinge = addHinge(world, anchor, arm, {0, 2, 0}, {0, 0, 1});
    hinge.holdSpeed = true, hinge.driveSpeed = 0, hinge.driveStrength = 100;
    run(world, 60);
    const Real weight = weightOf(world, arm), torque = weight * Real(0.5);
    const JointReaction r = reaction(world, 0);
    checkForce(r, {0, -weight, 0}, {0, 0, -torque}, torque, "привод держит плечо", mode);
    CHECK_NEAR(r.freedomImpulse / r.duration, torque, kShare * torque);
}

// Постоянный момент привода τ = 0,5 Н·м на шар, сидящий на оси: опора a держит вес шара (сила −m g) и получает момент
// −τ, по свободе на тело b — τ.
void driveForceReaction(Mode mode) {
    World world;
    setMode(world, mode);
    Body support;
    support.position = {0, 2, 0};
    const BodyId anchor = world.addBody(support);
    const BodyId wheel = world.addBody(Body::sphere(Real(0.1), 1000, {0, 2, 0}));
    addHinge(world, anchor, wheel, {0, 2, 0}, {0, 0, 1}).driveForce = Real(0.5);
    run(world, 60);
    const Real weight = weightOf(world, wheel);
    const JointReaction r = reaction(world, 0);
    CHECK(r.known, "постоянный привод, %s: реакция неизвестна", mode.name);
    if (!r.known) return;
    CHECK(((1 / r.duration) * r.impulse - Vector3{0, -weight, 0}).length() <= kShare * weight,
          "постоянный привод, %s: сила %.4f Н", mode.name, double(r.impulse.y / r.duration));
    CHECK(((1 / r.duration) * r.angularImpulse - Vector3{0, 0, Real(-0.5)}).length() <= kShare * Real(0.5),
          "постоянный привод, %s: момент на опору %.4f Н·м", mode.name, double(r.angularImpulse.z / r.duration));
    CHECK_NEAR(r.freedomImpulse / r.duration, Real(0.5), kShare * Real(0.5));
}

// Груз на вертикальном пути держит постоянная сила привода m g: опора получает её же вниз — вдоль пути, а не вдоль оси
// x.
void driveForceAlongPath(Mode mode) {
    World world;
    setMode(world, mode);
    const BodyId anchor = world.addBody(Body{});
    const BodyId load = world.addBody(Body::sphere(Real(0.05), 8000, {0, 0, 0}));
    PathJoint& path = addPathJoint(world, anchor, load, {}, {{0, -1, 0}, {0, 0, 0}, {0, 1, 0}});
    const Real weight = weightOf(world, load);
    path.driveForce = weight;
    run(world, 60);
    checkForce(reaction(world, 0), {0, -weight, 0}, {}, weight, "привод вдоль пути", mode);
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

// Плечо 0,5 м лежит на пределе хода шарнира: предел держит его моментом m g · 0,5 м вокруг +z мира. У верхнего предела
// ось шарнира смотрит в −z, и по свободе момент отрицателен. Проходами и точным решателем — одно и то же.
void limitHoldsArm(int conePoints, bool isUpper) {
    World world;
    setMode(world, kRealtime);
    world.settings.conePoints = conePoints;
    Body support;
    support.position = {0, 2, 0};
    const BodyId anchor = world.addBody(support);
    const BodyId arm = world.addBody(Body::box({Real(0.1), Real(0.1), Real(0.1)}, 500, {Real(0.5), 2, 0}));
    const Real side = isUpper ? -1 : 1;
    HingeJoint& hinge = addHinge(world, anchor, arm, {0, 2, 0}, {0, 0, side});
    hinge.lower = isUpper ? -1 : 0;
    hinge.upper = isUpper ? 0 : 1;
    run(world, 60);
    const Real torque = weightOf(world, arm) * Real(0.5);
    const JointReaction r = reaction(world, 0);
    CHECK_NEAR(r.freedomImpulse / r.duration, side * torque, kShare * torque);
}

} // namespace

void jointReactionTests() {
    hangingLoad(kRealtime, "шаровое",
                [](World& w, BodyId load, BodyId anchor) { addBallJoint(w, load, anchor, {0, 2, 0}); });
    hangingLoad(kRealtime, "шарнир",
                [](World& w, BodyId load, BodyId anchor) { addHinge(w, load, anchor, {0, 2, 0}, {0, 0, 1}); });
    hangingLoad(kRealtime, "сварка", [](World& w, BodyId load, BodyId anchor) { addWeld(w, load, anchor, {0, 2, 0}); });
    loadOnB(kRealtime);
    cantilever(kRealtime);
    motorHoldsArm(kRealtime);
    driveForceReaction(kRealtime), driveForceAlongPath(kRealtime);
    exactIsUnknown();
    for (const int conePoints : {0, 4096}) limitHoldsArm(conePoints, false), limitHoldsArm(conePoints, true);
}
