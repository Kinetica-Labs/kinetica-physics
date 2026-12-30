// Сочленение по кривой: тело идёт по ней без потерь, стоит у конца и поворачивается вслед за нею.
#include "Check.hpp"
#include "TestWorld.hpp"

#include <cmath>
#include <vector>

namespace {
using namespace kp;
using namespace kp::test;

// Сочленение по траектории на прямой — тот же ответ, что у ползуна: путь за секунду ½ g cos 30°.
void straightPathIsSlider() {
    World world;
    const BodyId base = world.addBody(anchor());
    const BodyId block = world.addBody(Body::box({0.1, 0.07, 0.05}, 1000));
    const Vector3 axis{Real(0.5), Real(-0.86602540378443865), 0};
    std::vector<Vector3> line;
    for (int k = -1; k <= 4; ++k) line.push_back(Real(2 * k) * axis);
    addPathJoint(world, base, block, {}, line).rotation = PathRotation::Fixed;
    run(world, 60);
    const Body& b = world.bodies()[1];
    const double along = double(b.position.dot(axis));
    CHECK_NEAR(along, 0.5 * 9.81 * 0.86602540378443865, 1e-8);
    CHECK(double((b.position - Real(along) * axis).length()) < 1e-8, "тело ушло с прямого пути на %.2e м",
          double((b.position - Real(along) * axis).length()));
    CHECK(1 - std::fabs(double(b.orientation.w)) < 1e-12, "тело на пути повернулось: w = %.15f",
          double(b.orientation.w));
}

// Шар на параболе y = x²/2 из покоя с высоты 0,5 м: связь пути работы не совершает — энергия
// сохраняется, а шар остаётся на кривой.
void beadKeepsEnergy() {
    for (const StepMethod method : kStepMethods) {
        World world = worldOf(method);
        const BodyId base = world.addBody(anchor({0, -1, 0}));
        const BodyId bead = world.addBody(Body::sphere(0.05, 1000, {-1, 0.5, 0}));
        std::vector<Vector3> valley;
        for (int k = -8; k <= 8; ++k) valley.push_back({Real(0.25 * k), Real(0.5 * 0.25 * k * 0.25 * k), 0});
        const PathJoint& rail = addPathJoint(world, base, bead, {-1, 0.5, 0}, valley);
        const double mass = massOf(world.body(bead)), fall = mass * 9.81 * 0.5;
        double drift = 0, off = 0;
        for (int step = 0; step < 120; ++step) {
            world.step(kFrame);
            const Body& b = world.bodies()[size_t(bead)];
            const double speed = double(b.linearVelocity().length());
            drift = std::fmax(
                drift, std::fabs(0.5 * mass * speed * speed + mass * 9.81 * (double(b.position.y) - 0.5)) / fall);
            const Vector3 local = world.bodies()[size_t(base)].pose().localPoint(b.position);
            off = std::fmax(off, double((local - rail.path().point(rail.path().closest(local))).length()));
        }
        CHECK(drift < (isExact(method) ? 2e-3 : 5e-2), "шар на пути, %s шаг: энергия ушла на %.2e от m g h",
              nameOf(method), drift);
        CHECK(off < (isExact(method) ? 1e-6 : 1e-3), "шар на пути, %s шаг: ушёл с кривой на %.2e м", nameOf(method),
              off);
    }
}

// Кольцо радиуса 1 м в горизонтальной плоскости, привод держит 1 м/с: за две секунды пройдено 2 м дуги.
void driveRunsAroundRing() {
    World world;
    const BodyId base = world.addBody(anchor({0, -1, 0}));
    const BodyId carriage = world.addBody(Body::box({0.1, 0.07, 0.05}, 1000, {1, 0, 0}));
    const Real c = Real(0.70710678118654752);
    const std::vector<Vector3> ring = {{1, 0, 0},  {c, 0, c},   {0, 0, 1},  {-c, 0, c},
                                       {-1, 0, 0}, {-c, 0, -c}, {0, 0, -1}, {c, 0, -c}};
    PathJoint& rail = addPathJoint(world, base, carriage, {1, 0, 0}, ring, true);
    rail.rotation = PathRotation::Fixed, rail.holdSpeed = true, rail.driveSpeed = 1;
    // Таблица длины дуги против прямого суммирования хорд на четверти кольца.
    double chords = 0;
    for (int k = 0; k < 4096; ++k)
        chords += double(
            (rail.path().point(Real(2.0 * (k + 1) / 4096)) - rail.path().point(Real(2.0 * k / 4096))).length());
    CHECK_NEAR(double(rail.path().length(2)), chords, 1e-6);
    const double start = double(coordinate(world, rail));
    double off = 0;
    for (int step = 0; step < 120; ++step) {
        world.step(kFrame);
        const Vector3 local = world.bodies()[size_t(base)].pose().localPoint(world.bodies()[size_t(carriage)].position);
        off = std::fmax(off, double((local - rail.path().point(rail.path().closest(local))).length()));
    }
    CHECK_NEAR(double(coordinate(world, rail)) - start, 2.0, 5e-3);
    CHECK(off < 1e-6, "вагонетка ушла с кольца на %.2e м", off);
}

// Брусок съезжает по прямому пути длиной 1 м под 30° к горизонту и встаёт у упора на конце кривой:
// за конец не уходит — координата продолжается за него по касательной, и предел хода это видит.
void openPathEndStops() {
    for (const StepMethod method : kStepMethods) {
        World world = worldOf(method);
        const BodyId base = world.addBody(anchor());
        const Vector3 axis{Real(0.86602540378443865), Real(-0.5), 0};
        std::vector<Vector3> line;
        for (int k = 0; k <= 4; ++k) line.push_back(Vector3{0, 3, 0} + Real(0.25 * k) * axis);
        addPathJoint(world, base, world.addBody(Body::box({0.1, 0.07, 0.05}, 1000, line[0])), line[0], line).rotation =
            PathRotation::Fixed;
        run(world, 240);
        const Body& b = world.bodies()[1];
        const double beyond = double((b.position - line[4]).dot(axis));
        CHECK(beyond < 1e-4 && beyond > -2e-4, "брусок у конца пути, %s шаг: %.2e м за концом", nameOf(method), beyond);
        CHECK(double(b.linearVelocity().length()) < 1e-6, "брусок у конца пути, %s шаг: скорость %.2e м/с",
              nameOf(method), double(b.linearVelocity().length()));
    }
}

// Вагон на кольце поворачивается вслед за кривой: касательная и нормаль кривой в осях тела остаются
// теми же, что в начале. Плоское кольцо радиуса 1 м — 2 с; волнистое (остаток поворота нормали за
// круг распределён по длине) — полный круг.
void wagonTurnsWithPath(StepMethod method, bool wavy) {
    World world = worldOf(method);
    const BodyId base = world.addBody(anchor({0, -1, 0}));
    const Real c = Real(0.70710678118654752);
    const Real around[8][2] = {{1, 0}, {c, c}, {0, 1}, {-c, c}, {-1, 0}, {-c, -c}, {0, -1}, {c, -c}};
    std::vector<Vector3> ring;
    for (int k = 0; k < 8; ++k) ring.push_back({around[k][0], wavy && k % 2 ? Real(0.4) : Real(0), around[k][1]});
    const BodyId wagon = world.addBody(Body::box({0.05, 0.04, 0.1}, 1000, ring[0]));
    PathJoint& rail = addPathJoint(world, base, wagon, ring[0], ring, true);
    rail.rotation = PathRotation::FollowPath, rail.holdSpeed = true, rail.driveSpeed = 1;
    const auto place = [&] {
        return rail.path().closest(world.bodies()[0].pose().localPoint(world.bodies()[1].position));
    };
    const auto inBody = [&](Vector3 inSeat) {
        return world.bodies()[1].orientation.rotateInverse(world.bodies()[0].pose().direction(inSeat));
    };
    const Vector3 tangent = inBody(rail.path().tangent(place())), normal = inBody(rail.path().normal(place()));
    const double start = double(coordinate(world, rail));
    const int frames = wavy ? int(60 * double(rail.path().length())) : 120;
    double astray = 0;
    for (int step = 0; step < frames; ++step) {
        world.step(kFrame);
        astray = std::fmax(astray, double((inBody(rail.path().tangent(place())) - tangent).length()));
        astray = std::fmax(astray, double((inBody(rail.path().normal(place())) - normal).length()));
    }
    CHECK(astray < (isExact(method) ? 1e-6 : 2e-3),
          "вагон вслед за %s кольцом, %s шаг: отстал от поворота кривой на %.2e рад", wavy ? "волнистым" : "плоским",
          nameOf(method), astray);
    const double spin = double(world.bodies()[1].angularVelocity().length());
    CHECK_NEAR(spin, double(rail.path().turning(place()).length()), isExact(method) ? 1e-3 : 2e-2);
    if (wavy) return;
    CHECK_NEAR(double(coordinate(world, rail)) - start, 2.0, 5e-3);
    CHECK_NEAR(spin, 1.0, 0.03);
}

// Координата пути за концами открытой кривой: длина дуги плюс смещение по касательной в конце.
void coordinateGoesBeyondEnds() {
    World world;
    const BodyId base = world.addBody(anchor());
    const BodyId block = world.addBody(Body::box({0.1, 0.07, 0.05}, 1000, {Real(-0.01), 0, 0}));
    const PathJoint& rail = addPathJoint(world, base, block, {Real(-0.01), 0, 0}, {{0, 0, 0}, {0.5, 0, 0}, {1, 0, 0}});
    CHECK_NEAR(double(coordinate(world, rail)), -0.01, 1e-12);
    world.body(block).position = {Real(1.02), Real(0.003), 0};
    CHECK_NEAR(double(coordinate(world, rail)), 1.02, 1e-12);
}

// Две точки круга не дают: замкнутая кривая через них — тот же отрезок с концами.
void twoPointsAreNotALoop() {
    const Path path({{0, 0, 0}, {1, 0, 0}}, true);
    CHECK(!path.closed(), "кривая через две точки названа замкнутой");
    for (const Real u : {Real(0), Real(0.5), Real(1)}) {
        CHECK((path.tangent(u) - Vector3{1, 0, 0}).length() < 1e-12, "касательная отрезка при u = %g", double(u));
        CHECK(std::fabs(double(path.normal(u).length()) - 1) < 1e-12, "нормаль отрезка при u = %g", double(u));
    }
}

} // namespace

void pathJointTests() {
    straightPathIsSlider();
    beadKeepsEnergy();
    driveRunsAroundRing();
    openPathEndStops();
    for (const StepMethod method : kStepMethods) wagonTurnsWithPath(method, false), wagonTurnsWithPath(method, true);
    coordinateGoesBeyondEnds();
    twoPointsAreNotALoop();
}
