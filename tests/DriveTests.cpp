// Ползуны и шарниры с приводом, сухим трением и пределом хода в основном шаге против формул механики: v = F t / m,
// ω = τ t / I, закон Кулона для схваченного груза. Допуски записаны до прогона.
#include "Check.hpp"

#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cmath>

namespace {
using namespace kp;

constexpr Real kFrame = Real(1) / 60;
constexpr double kSpeedShare = 1e-3; // доля скорости по формуле
constexpr double kStill = 1e-4;      // м или рад: стоит
constexpr double kLimitDepth = 1e-4; // м или рад: заход за предел хода
constexpr double kRailGap = 5e-4;    // м: расхождение ползунов под грузом в 100 раз тяжелее пальца

World makeWorld(Vector3 gravity = {}) {
    World world;
    world.method = StepMethod::Realtime;
    world.sleeping = false;
    world.gravity = gravity;
    return world;
}

double mass(const Body& body) { return 1 / double(body.mass.inverseMass); }
double inertiaAboutZ(const Body& body) { return 1 / double(body.mass.inverseInertia.z); }

// Брусок 1 м длиной на неподвижном основании: ползун вдоль x или шарнир вокруг z.
struct Slide {
    World world;
    BodyId block;
    SliderJoint& joint;

    explicit Slide(Vector3 gravity = {}, Vector3 axis = {1, 0, 0})
        : world(makeWorld(gravity)), block(addBlock(world)), joint(addSlider(world, BodyId(0), block, {}, axis)) {}
    static BodyId addBlock(World& world) {
        world.addBody(Body::box({0.1, 0.1, 0.1}, 0, {0, 0, -2}));
        return world.addBody(Body::box({0.5, 0.1, 0.1}, 500));
    }
    const Body& body() const { return world.body(block); }
};

struct Turn {
    World world;
    BodyId block;
    HingeJoint& joint;

    explicit Turn(Vector3 gravity = {}, Vector3 pivot = {})
        : world(makeWorld(gravity)), block(Slide::addBlock(world)),
          joint(addHinge(world, BodyId(0), block, pivot, {0, 0, 1})) {}
    const Body& body() const { return world.body(block); }
};

void motorPushesWithItsStrength() {
    Slide slide;
    slide.joint.holdSpeed = true, slide.joint.driveSpeed = 2, slide.joint.driveStrength = 20;
    for (int i = 0; i < 30; ++i) slide.world.step(kFrame);
    CHECK_NEAR(slide.body().linearVelocity().x, 20 * 0.5 / mass(slide.body()), kSpeedShare * 0.5);
    for (int i = 0; i < 270; ++i) slide.world.step(kFrame);
    CHECK_NEAR(slide.body().linearVelocity().x, 2, kSpeedShare * 2);

    Turn turn;
    turn.joint.holdSpeed = true, turn.joint.driveSpeed = 3, turn.joint.driveStrength = 1;
    const double inertia = inertiaAboutZ(turn.body());
    for (int i = 0; i < 30; ++i) turn.world.step(kFrame);
    CHECK_NEAR(turn.body().angularVelocity().z, 0.5 / inertia, kSpeedShare * 0.5 / inertia);
    for (int i = 0; i < 570; ++i) turn.world.step(kFrame);
    CHECK_NEAR(turn.body().angularVelocity().z, 3, kSpeedShare * 3);
}

void constantDriveForceAccelerates() {
    Slide slide;
    slide.joint.driveForce = 20;
    for (int i = 0; i < 60; ++i) slide.world.step(kFrame);
    CHECK_NEAR(slide.body().linearVelocity().x, 20 / mass(slide.body()), kSpeedShare * 20 / mass(slide.body()));
}

// Момент силы извне (Body::torque) складывается с моментом мотора: до предела мотор держит скорость, сверх — уступает.
void motorResistsOuterTorque() {
    for (const double load : {0.5, 1.5}) {
        Turn turn;
        turn.joint.holdSpeed = true, turn.joint.driveSpeed = 0, turn.joint.driveStrength = 4;
        for (int i = 0; i < 60; ++i) {
            applyTorque(turn.world.body(turn.block), {0, 0, Real(4 * load)});
            turn.world.step(kFrame);
        }
        const double speed = std::max(0.0, load - 1) * 4 / inertiaAboutZ(turn.body());
        CHECK_NEAR(turn.body().angularVelocity().z, speed, std::max(kSpeedShare * speed, kStill));
    }
}

void dryFrictionHoldsUpToItsStrength() {
    for (const double load : {0.9, 1.5}) {
        Slide slide;
        slide.joint.friction = 30;
        for (int i = 0; i < 60; ++i) {
            slide.world.body(slide.block).force += Vector3{Real(30 * load), 0, 0};
            slide.world.step(kFrame);
        }
        const double speed = std::max(0.0, load - 1) * 30 / mass(slide.body());
        CHECK_NEAR(slide.body().linearVelocity().x, speed, std::max(kSpeedShare * speed, kStill));
        if (load < 1) CHECK_NEAR(slide.body().position.x, 0, kStill);
    }
}

// Груз падает до предела и остаётся на нём; за предел не заходит ни в один кадр.
void limitStopsTheFall() {
    Slide slide({0, Real(-9.81), 0}, {0, 1, 0});
    slide.joint.lower = Real(-0.5), slide.joint.upper = Real(0.2);
    double least = 0;
    for (int i = 0; i < 120; ++i) {
        slide.world.step(kFrame);
        least = std::min(least, double(slide.joint.coordinate(slide.world.bodies())));
    }
    CHECK(least > -0.5 - kLimitDepth, "ползун дошёл до %.6f м", least);
    CHECK_NEAR(slide.joint.coordinate(slide.world.bodies()), -0.5, kStill);

    Turn turn({0, Real(-9.81), 0}, {Real(-0.5), 0, 0});
    turn.joint.lower = Real(-0.7), turn.joint.upper = Real(0.7);
    double lowest = 0;
    for (int i = 0; i < 120; ++i) {
        turn.world.step(kFrame);
        lowest = std::min(lowest, double(turn.joint.coordinate(turn.world.bodies())));
    }
    CHECK(lowest > -0.7 - kLimitDepth, "шарнир дошёл до %.6f рад", lowest);
    CHECK_NEAR(turn.joint.coordinate(turn.world.bodies()), -0.7, kStill);
}

// Два пальца на ползунах сжимают груз силой F каждый и поднимают его с ускорением a. По закону Кулона он держится, пока
// 2 μ F > m (g + a); margin — запас этой силы.
void gripFollowsCoulomb(double load, double margin) {
    constexpr double kHalf = 0.05, kMu = 0.5, kAcceleration = 2, kGravity = 9.81;
    World world = makeWorld({0, Real(-kGravity), 0});
    const BodyId base = world.addBody(Body::box({0.05, 0.05, 0.05}, 0, {0, 3, 0}));
    const BodyId carriage = world.addBody(Body::box({0.3, 0.03, 0.1}, 500, {0, 0.5, 0}));
    addSlider(world, base, carriage, {0, 0.5, 0}, {0, 1, 0}).holdSpeed = true;
    for (const double side : {-1.0, 1.0}) {
        const Vector3 at{Real(0.071 * side), Real(0.26), 0};
        const BodyId finger = world.addBody(Body::box({0.02, 0.2, 0.05}, 500, at));
        world.body(finger).friction = Real(kMu);
        SliderJoint& rail = addSlider(world, carriage, finger, {at.x, 0.5, 0}, {Real(-side), 0, 0});
        rail.holdSpeed = true, rail.driveSpeed = Real(0.1);
        rail.driveStrength = Real(margin * load * (kGravity + kAcceleration) / (2 * kMu));
    }
    const double density = load / (8 * kHalf * kHalf * kHalf);
    const BodyId cube = world.addBody(Body::box({kHalf, kHalf, kHalf}, Real(density), {0, 0.12, 0}));
    world.body(cube).friction = Real(kMu);
    world.addBody(Body::box({0.04, 0.01, 0.04}, 0, {0, 0.06, 0})); // подставка, пока пальцы сжимаются

    const auto slip = [&] { return double(world.body(cube).position.y - world.body(carriage).position.y) + 0.38; };
    double speed = 0, gap = 0;
    for (int i = 0; i < 240; ++i) {
        if (i >= 60 && i < 75) speed += kAcceleration / 60;
        if (i >= 150) speed = std::max(0.0, speed - kAcceleration / 60);
        world.joint<SliderJoint>(0).driveSpeed = Real(speed);
        world.step(kFrame);
        gap = std::max(gap, double(world.joints().largestError(world.bodies())));
    }
    CHECK(gap < kRailGap, "груз %g кг, запас %g: ползуны разошлись на %.3f мм", load, margin, 1e3 * gap);
    CHECK((std::abs(slip()) < 5e-3) == (margin > 1), "груз %g кг, запас %g: сполз на %.2f мм", load, margin, 1e3 * slip());
}

// Привод положения идёт к цели с заданной скоростью: приходит за «путь / скорость» и не проскакивает её.
void servoArrivesOnTime(StepMethod method) {
    constexpr double kTarget = 1, kSpeed = 2, kOvershoot = 1e-3; // рад, рад/с, рад
    Turn turn;
    turn.world.method = method;
    turn.joint.holdPosition = true, turn.joint.drivePosition = Real(kTarget), turn.joint.driveSpeed = Real(kSpeed);
    double farthest = 0;
    for (int i = 1; i <= 60; ++i) {
        turn.world.step(kFrame);
        const double at = turn.joint.coordinate(turn.world.bodies());
        farthest = std::max(farthest, at);
        if (i == 15) CHECK_NEAR(at, 0.25 * kSpeed, kSpeed / 60 + kStill);
        if (i >= 32) CHECK_NEAR(at, kTarget, kOvershoot);
    }
    CHECK(farthest < kTarget + kOvershoot, "шаг %d: привод проскочил цель на %.6f рад", int(method), farthest - kTarget);
}

// Груз на конце метрового рычага: момента хватает с запасом, и рычаг стоит под нужным углом.
void servoHoldsLoad(StepMethod method, double load) {
    constexpr double kSag = 1.7e-3; // рад: 0,1°
    World world = makeWorld({0, Real(-9.81), 0});
    world.method = method;
    world.addBody(Body::box({0.1, 0.1, 0.1}, 0, {0, 0, -2}));
    const BodyId arm = world.addBody(Body::box({0.5, 0.05, 0.05}, 100, {0.5, 0, 0}));
    const BodyId weight = world.addBody(Body::box({0.1, 0.1, 0.1}, Real(load / 0.008), {1, 0, 0}));
    world.body(arm).filter.group = world.body(weight).filter.group = 1;
    addWeld(world, arm, weight, {1, 0, 0});
    HingeJoint& motor = addHinge(world, BodyId(0), arm, {}, {0, 0, 1});
    motor.holdPosition = true, motor.drivePosition = Real(0.5), motor.driveSpeed = 1;
    motor.driveStrength = Real(20 * 9.81 * (load + 1));
    double worst = 0;
    for (int i = 0; i < 300; ++i) {
        world.step(kFrame);
        if (i >= 60) worst = std::max(worst, std::abs(double(motor.coordinate(world.bodies())) - 0.5));
    }
    CHECK(worst < kSag, "шаг %d, груз %g кг: рычаг ушёл на %.5f рад", int(method), load, worst);
}

// Привод поднимает груз на метровом рычаге ровно с той скоростью, которую держит: груз его не замедляет.
void motorKeepsSpeedUnderLoad(double load) {
    constexpr double kLag = 1e-4; // доля скорости
    World world = makeWorld({0, Real(-9.81), 0});
    world.addBody(Body::box({0.05, 0.05, 0.05}, 0, {0, 0, -1}));
    const BodyId arm = world.addBody(Body::box({0.5, 0.03, 0.03}, 1000, {0.5, 0, 0}));
    const BodyId weight = world.addBody(Body::box({0.05, 0.05, 0.05}, Real(load / 0.001), {1, 0, 0}));
    world.body(arm).filter.group = world.body(weight).filter.group = 1;
    HingeJoint& motor = addHinge(world, BodyId(0), arm, {}, {0, 0, 1});
    motor.holdSpeed = true, motor.driveSpeed = 1;
    motor.driveStrength = Real(20 * 9.81 * (load + 4));
    addWeld(world, arm, weight, {1, 0, 0});
    for (int i = 0; i < 5; ++i) world.step(kFrame);
    const double from = motor.coordinate(world.bodies());
    for (int i = 0; i < 30; ++i) world.step(kFrame);
    const double passed = double(motor.coordinate(world.bodies())) - from;
    CHECK(std::abs(passed / 0.5 - 1) < kLag, "груз %g кг: за полсекунды %.6f рад вместо 0,5", load, passed);
}

// Груз тяжелее силы привода опускается с ускорением g − F / m.
void servoYieldsToHeavyLoad() {
    Slide slide({0, Real(-9.81), 0}, {0, 1, 0});
    const double acceleration = 9.81 / 4;
    slide.joint.holdPosition = true, slide.joint.driveSpeed = 1;
    slide.joint.driveStrength = Real(mass(slide.body()) * (9.81 - acceleration));
    for (int i = 0; i < 60; ++i) slide.world.step(kFrame);
    CHECK_NEAR(slide.body().linearVelocity().y, -acceleration, kSpeedShare * acceleration);
}

void servoTakesShortWayAndRespectsLimits() {
    Turn turn;
    turn.joint.holdPosition = true, turn.joint.driveSpeed = 3, turn.joint.drivePosition = 3;
    for (int i = 0; i < 90; ++i) turn.world.step(kFrame);
    turn.joint.drivePosition = -3; // через ±π — 0,28 рад, а назад — 6
    for (int i = 0; i < 15; ++i) turn.world.step(kFrame);
    CHECK_NEAR(turn.joint.coordinate(turn.world.bodies()), -3, kStill);

    Slide slide;
    slide.joint.upper = Real(0.3), slide.joint.lower = Real(-0.3);
    slide.joint.holdPosition = true, slide.joint.driveSpeed = 1, slide.joint.drivePosition = 1;
    for (int i = 0; i < 60; ++i) slide.world.step(kFrame);
    CHECK_NEAR(slide.joint.coordinate(slide.world.bodies()), 0.3, kStill);
}

// Пришедший к цели привод даёт телу уснуть, а новая цель его будит.
void servoWakesForNewTarget() {
    Slide slide({0, Real(-9.81), 0});
    slide.world.sleeping = true;
    slide.joint.holdPosition = true, slide.joint.driveSpeed = 1, slide.joint.drivePosition = Real(0.2);
    for (int i = 0; i < 180; ++i) slide.world.step(kFrame);
    CHECK(slide.world.report().asleep == 1, "у цели спит тел: %d", int(slide.world.report().asleep));
    slide.joint.drivePosition = Real(-0.2);
    for (int i = 0; i < 60; ++i) slide.world.step(kFrame);
    CHECK_NEAR(slide.joint.coordinate(slide.world.bodies()), -0.2, kStill);
}
} // namespace

void driveTests() {
    motorPushesWithItsStrength();
    constantDriveForceAccelerates();
    motorResistsOuterTorque();
    dryFrictionHoldsUpToItsStrength();
    limitStopsTheFall();
    for (const StepMethod method : {StepMethod::Realtime, StepMethod::Exact}) {
        servoArrivesOnTime(method);
        servoHoldsLoad(method, 1);
        servoHoldsLoad(method, 100);
    }
    for (const double load : {1.0, 100.0, 1000.0}) motorKeepsSpeedUnderLoad(load);
    servoYieldsToHeavyLoad();
    servoTakesShortWayAndRespectsLimits();
    servoWakesForNewTarget();
    for (const double load : {1.0, 10.0, 100.0})
        for (const double margin : {0.9, 1.05, 1.5, 3.0}) gripFollowsCoulomb(load, margin);
}
