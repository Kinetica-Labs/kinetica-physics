// Предел наклона шарового сочленения против точных ответов: стержень ложится на край конуса и кружит по нему.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cmath>

using namespace kp;
using namespace kp::test;

namespace {

constexpr double kGravity = 9.81, kHalfLength = 0.5;
constexpr double kEdge = 0.5;     // рад
constexpr double kOutside = 1e-3; // рад: за край не дальше
const BodyId kRod{1};

// Стержень длиной 1 м висит на шаровом сочленении под углом tilt к вертикали; ось конуса смотрит вниз (down) или вверх.
World rodOnCone(double tilt, bool down, StepMethod method) {
    World world;
    world.method = method;
    world.sleeping = false;
    world.gravity = {0, Real(-kGravity), 0};
    world.addBody(Body::box({Real(0.05), Real(0.05), Real(0.05)}, 0, {0, 0, -1}));
    const Real side = down ? -1 : 1;
    world.addBody(Body::box({Real(0.02), Real(kHalfLength), Real(0.02)}, 1000, {0, side * Real(kHalfLength), 0}));
    addBallJoint(world, BodyId{0}, kRod, {}, {0, side, 0}).coneHalfAngle = Real(kEdge);
    Body& rod = world.body(kRod);
    rod.orientation = Quaternion{Real(std::cos(tilt / 2)), 0, 0, Real(std::sin(tilt / 2))};
    rod.position = rod.orientation.rotate({0, side * Real(kHalfLength), 0});
    return world;
}

double tiltOf(const World& world) {
    const auto& joint = static_cast<const BallAndSocketJoint&>(world.joints()[0]);
    return joint.tilt(world.bodies()[0], world.bodies()[1]);
}

// Стоящий стержень падает и ложится на край конуса.
void fallsToTheEdge(StepMethod method) {
    World world = rodOnCone(0.1, false, method);
    double most = 0;
    for (int i = 0; i < 240; ++i) {
        world.step(kFrame);
        most = std::max(most, tiltOf(world));
    }
    CHECK(most < kEdge + kOutside, "шаг %d: наклон дошёл до %.6f рад", int(method), most);
    CHECK_NEAR(tiltOf(world), kEdge, kOutside);
}

// Лёгкий стержень (1,6 кг) лежит на краю, на его конце на шаровом сочленении качается тонна.
void holdsTonOnTheEdge() {
    World world = rodOnCone(kEdge, false, StepMethod::Realtime);
    const Vector3 tip = Real(2) * world.body(kRod).position;
    Body load = Body::box({Real(0.25), Real(0.25), Real(0.25)}, 8000, tip - Vector3{0, Real(0.8), 0});
    load.filter.group = world.body(kRod).filter.group = 1;
    const BodyId id = world.addBody(load);
    addBallJoint(world, kRod, id, tip);
    world.body(id).linearMomentum = {0, 0, Real(500)};
    double most = 0;
    for (int i = 0; i < 600; ++i) {
        world.step(kFrame);
        most = std::max(most, tiltOf(world));
    }
    CHECK(most < kEdge + kOutside, "тонна на конце стержня: наклон дошёл до %.6f рад", most);
}

// Пока край далеко, качание такое же, как без предела.
void swingsFreelyInside(StepMethod method) {
    World limited = rodOnCone(0.3, true, method);
    World free = rodOnCone(0.3, true, method);
    static_cast<BallAndSocketJoint&>(free.joint<BallAndSocketJoint>(0)).coneHalfAngle = kPi;
    double worst = 0;
    for (int i = 0; i < 300; ++i) {
        limited.step(kFrame), free.step(kFrame);
        worst = std::max(worst, double((limited.body(kRod).position - free.body(kRod).position).length()));
    }
    CHECK(worst < 1e-3, "шаг %d: конус сдвинул качание на %.6f м", int(method), worst);
}

struct Circling {
    double turned = 0;  // рад вокруг вертикали
    double outside = 0; // рад: дальше всего от края
};

// Стержень на краю раскручен вокруг вертикали до spin, рад/с.
Circling circleOnTheEdge(StepMethod method, double spin, double seconds) {
    World world = rodOnCone(kEdge, true, method);
    Body& rod = world.body(kRod);
    const Vector3 turning{0, Real(spin), 0};
    const Vector3 local = rod.orientation.rotateInverse(turning);
    const Vector3 inverse = rod.mass.inverseInertia;
    rod.angularMomentum = rod.orientation.rotate({local.x / inverse.x, local.y / inverse.y, local.z / inverse.z});
    rod.linearMomentum = (1 / rod.mass.inverseMass) * turning.cross(rod.position);
    const auto heading = [&] {
        const Vector3 at = world.body(kRod).position;
        return std::atan2(double(-at.z), double(at.x));
    };
    Circling result;
    double before = heading();
    for (int i = 0; i < int(seconds * 60); ++i) {
        world.step(kFrame);
        const double now = heading();
        result.turned += std::remainder(now - before, 2 * double(kPi));
        result.outside = std::max(result.outside, std::abs(tiltOf(world) - kEdge));
        before = now;
    }
    return result;
}

// Быстрее свободного конического маятника стержень держит край конуса. Трения у края нет, поэтому скорость постоянна:
// угол вокруг вертикали равен spin · t.
void circlesAlongTheEdge(StepMethod method) {
    constexpr double kSpin = 6, kSeconds = 10; // рад/с, с
    constexpr double kLagShare = 1e-3;         // доля пройденного угла, как у приводов
    const Circling got = circleOnTheEdge(method, kSpin, kSeconds);
    CHECK(got.outside < kOutside, "шаг %d: стержень отошёл от края на %.6f рад", int(method), got.outside);
    CHECK(std::abs(got.turned - kSpin * kSeconds) < kLagShare * kSpin * kSeconds, "шаг %d: прошёл %.6f рад вместо %.0f",
          int(method), got.turned, kSpin * kSeconds);
}

// 60 рад/с — 7° за подшаг: без поправки на поворот края ось отставала от него на 2,4 мрад.
void keepsTheEdgeWhenFast() {
    const Circling got = circleOnTheEdge(StepMethod::Realtime, 60, 10);
    CHECK(got.outside < kOutside, "60 рад/с: стержень отошёл от края на %.6f рад", got.outside);
}

} // namespace

void coneLimitTests() {
    for (const StepMethod method : {StepMethod::Realtime, StepMethod::Exact}) {
        fallsToTheEdge(method);
        swingsFreelyInside(method);
        circlesAlongTheEdge(method);
    }
    keepsTheEdgeWhenFast();
    holdsTonOnTheEdge();
}
