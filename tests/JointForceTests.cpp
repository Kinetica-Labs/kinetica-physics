// Силы в сочленениях: привод, предел хода, пружина, демпфер, сухое трение, упругая привязь.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "collision/PairFinder.hpp"

#include <cmath>

namespace {
using namespace kp;
using namespace kp::test;

// Маховик на вертикальной оси, без тяжести.
struct Flywheel {
    World world = weightless();
    HingeJoint& axle;

    explicit Flywheel(double spin = 0) : axle(attach(world, spin)) {}
    const Body& wheel() const { return world.bodies()[1]; }
    double angle() const { return double(coordinate(world, axle)); }

private:
    static HingeJoint& attach(World& world, double spin) {
        Body wheel = Body::cylinder(0.05, 0.3, 1000, {0, 0.2, 0});
        wheel.angularMomentum = {0, Real(spin) / wheel.mass.inverseInertia.y, 0};
        const BodyId base = world.addBody(anchor());
        return addHinge(world, base, world.addBody(wheel), {0, 0.2, 0}, {0, 1, 0});
    }
};

// Брусок 0,6 м торцом на горизонтальном шарнире: тяжесть тянет его вниз.
struct Arm {
    World world;
    HingeJoint& elbow;

    Arm() : elbow(attach(world)) {}
    const Body& bar() const { return world.bodies()[1]; }
    double angle() const { return double(coordinate(world, elbow)); }

private:
    static HingeJoint& attach(World& world) {
        const BodyId base = world.addBody(anchor());
        return addHinge(world, base, world.addBody(Body::box({0.3, 0.03, 0.03}, 1000, {0.3, 0, 0})), {}, {0, 0, 1});
    }
};

// Груз на ползуне у неподвижной опоры.
struct Lift {
    World world;
    SliderJoint& rail;

    explicit Lift(Vector3 axis = {0, 1, 0}, const Body& base = anchor()) : rail(attach(world, axis, base)) {}
    double mass() const { return massOf(world.bodies()[1]); }
    double height() const { return double(coordinate(world, rail)); }

private:
    static SliderJoint& attach(World& world, Vector3 axis, const Body& base) {
        const BodyId support = world.addBody(base);
        return addSlider(world, support, world.addBody(Body::box({0.1, 0.07, 0.05}, 1000)), {}, axis);
    }
};

// Постоянный момент: ω = M t / I, угол — M t² / 2I.
void torqueSpinsFlywheel() {
    Flywheel flywheel;
    flywheel.axle.driveForce = Real(0.5);
    run(flywheel.world, 60);
    const Body& wheel = flywheel.wheel();
    const double rate = 0.5 * double(wheel.mass.inverseInertia.y); // M / I
    CHECK_NEAR(double(wheel.angularVelocity().y), rate, 1e-9 * rate);
    // Угол приводится к отрезку от −π до π.
    const double turns = std::round((rate / 2 - flywheel.angle()) / 6.283185307179586);
    CHECK_NEAR(flywheel.angle() + 6.283185307179586 * turns, rate / 2, 1e-9 * rate);
    const double away = double((wheel.position - Vector3{0, 0.2, 0}).length());
    CHECK(away < 1e-9, "маховик ушёл с оси на %.2e м", away);
}

// Привод скорости вращает брусок ровно, вопреки тяжести.
void speedDriveIgnoresWeight() {
    Arm arm;
    arm.elbow.holdSpeed = true, arm.elbow.driveSpeed = Real(2);
    double worst = 0;
    for (int step = 0; step < 45; ++step) {
        arm.world.step(kFrame);
        worst = std::fmax(worst, std::fabs(double(arm.bar().angularVelocity().z) - 2));
    }
    CHECK(worst < 1e-9, "привод скорости шарнира отклонился на %.2e рад/с", worst);
    CHECK_NEAR(arm.angle(), 1.5, 1e-6);
}

// Сила привода, равная весу, держит груз; вдвое большая — поднимает с ускорением g.
void driveForceLifts() {
    for (double load : {1.0, 2.0}) {
        Lift lift;
        lift.rail.driveForce = Real(load * 9.81) / lift.world.bodies()[1].mass.inverseMass;
        run(lift.world, 60);
        CHECK_NEAR(lift.height(), (load - 1) * 9.81 / 2, 1e-9);
    }
}

// Привод скорости как привод положения: скорость пропорциональна отклонению от нужного угла.
void speedDriveReachesAngle() {
    Arm arm;
    arm.elbow.holdSpeed = true;
    for (int step = 0; step < 240; ++step) {
        arm.elbow.driveSpeed = 5 * (Real(1) - coordinate(arm.world, arm.elbow));
        arm.world.step(kFrame);
    }
    CHECK_NEAR(arm.angle(), 1.0, 1e-6);
}

// Маятник падает из горизонтали до нижнего предела −0,6 рад: дальше не идёт и остаётся на нём в покое
// (удар о предел неупругий).
void pendulumStopsAtLimit() {
    Arm arm;
    arm.elbow.lower = Real(-0.6);
    double lowest = 0;
    for (int step = 0; step < 120; ++step) {
        arm.world.step(kFrame);
        lowest = std::fmin(lowest, arm.angle());
    }
    CHECK(lowest > -0.6 - 1e-6, "маятник прошёл предел на %.2e рад", -0.6 - lowest);
    const double off = std::fabs(arm.angle() + 0.6), speed = double(arm.bar().angularVelocity().length());
    CHECK(off < double(kLimitBand), "маятник остановился в %.2e рад от предела", off);
    CHECK(speed < 1e-9, "маятник у предела движется: %.2e рад/с", speed);
}

// Предел на любой скорости: за один шаг маховик прошёл бы от 1,7 до 800 рад, а предел — в одном радиане.
void limitStopsAnySpeed() {
    for (double spin : {100.0, 500.0, 5000.0, 50000.0}) {
        Flywheel flywheel(spin);
        flywheel.axle.upper = 1;
        flywheel.world.step(kFrame);
        const double off = std::fabs(flywheel.angle() - 1), left = double(flywheel.wheel().angularVelocity().length());
        CHECK(off < double(kLimitBand), "маховик на %.0f рад/с остановился в %.2e рад от предела", spin, off);
        CHECK(left < 1e-9 * spin, "маховик на %.0f рад/с после предела вращается: %.2e рад/с", spin, left);
    }
}

// Опора без формы (Body{}): поиск момента предела спрашивает у неё охватывающий радиус.
void limitWorksOnShapelessBase() {
    Lift lift({0, 1, 0}, Body{});
    lift.rail.lower = Real(-0.2);
    run(lift.world, 60);
    const double off = std::fabs(lift.height() + 0.2);
    CHECK(off < double(kLimitBand), "ползун на опоре без формы остановился в %.2e м от предела", off);
}

// Ползун падает до нижнего предела и стоит на нём; отпущенный вверх — до верхнего.
void sliderStopsAtBothLimits() {
    Lift lift;
    lift.rail.lower = Real(-0.2), lift.rail.upper = Real(0.3);
    double lowest = 0;
    for (int step = 0; step < 60; ++step) {
        lift.world.step(kFrame);
        lowest = std::fmin(lowest, lift.height());
    }
    double off = std::fabs(lift.height() + 0.2);
    CHECK(lowest > -0.2 - 1e-6, "ползун прошёл нижний предел на %.2e м", -0.2 - lowest);
    CHECK(off < double(kLimitBand), "ползун остановился в %.2e м от нижнего предела", off);

    lift.rail.driveForce = 3 * Real(9.81) / lift.world.bodies()[1].mass.inverseMass;
    double highest = -1;
    for (int step = 0; step < 60; ++step) {
        lift.world.step(kFrame);
        highest = std::fmax(highest, lift.height());
    }
    off = std::fabs(lift.height() - 0.3);
    CHECK(highest < 0.3 + 1e-6, "ползун прошёл верхний предел на %.2e м", highest - 0.3);
    CHECK(off < double(kLimitBand), "ползун остановился в %.2e м от верхнего предела", off);
}

// Привод скорости с пределом силы на горизонтальном бруске, который уже вращается с заданной скоростью
// 0,5 рад/с. Момент тяжести M = m g d. Привод вдвое сильнее держит скорость; вдвое слабее — давит во всю
// силу, и брусок замедляется с ускорением (M − M/2) / I относительно оси.
void weakDriveYields() {
    for (double share : {2.0, 0.5}) {
        Arm arm;
        Body& bar = arm.world.body(BodyId(1));
        const double mass = massOf(bar), weight = mass * 9.81 * 0.3;
        const double inertia = 1 / double(bar.mass.inverseInertia.z) + mass * 0.09;
        bar.linearMomentum = {0, Real(mass * 0.5 * 0.3), 0};
        bar.angularMomentum = {0, 0, Real(0.5) / bar.mass.inverseInertia.z};
        arm.elbow.holdSpeed = true, arm.elbow.driveSpeed = Real(0.5), arm.elbow.driveStrength = Real(share * weight);
        for (int step = 0; step < 2; ++step) arm.world.step(Real(1) / 600);
        const double speed = double(arm.bar().angularVelocity().z);
        // Привод с конечной силой в ударе не участвует, и скорость после отрезка не выправляется точно:
        // остаётся ошибка интегрирования второго порядка по шагу.
        if (share > 1) CHECK_NEAR(speed, 0.5, 1e-6);
        else CHECK_NEAR(speed, 0.5 - (1 - share) * weight / inertia / 300, 1e-3 * weight / inertia / 300);
    }
}

// Привод вместе с контактом: толкатель на ползуне с приводом скорости и пределом силы
// 200 Н двигает ящик по полу и прижимает его к стене. Ящик не раздавлен, толкатель встал.
void pusherPressesCrate() {
    World world;
    world.addBody(slab());
    const BodyId wall = world.addBody(Body::box({0.1, 0.5, 0.5}, 0, {1.1, 0.5, 0}));
    const BodyId crate = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0.5, 0.1, 0}));
    const BodyId base = world.addBody(anchor({-1, 2, 0}));
    const BodyId pusher = world.addBody(Body::box({0.05, 0.1, 0.1}, 1000, {0.2, 0.15, 0}));
    SliderJoint& ram = addSlider(world, base, pusher, {0.2, 0.15, 0}, {1, 0, 0});
    ram.holdSpeed = true, ram.driveSpeed = Real(0.5), ram.driveStrength = 200;
    double deepest = 0;
    bool stalled = false;
    for (int step = 0; step < 150; ++step) {
        world.step(kFrame);
        stalled = stalled || world.report().stalled;
        deepest = std::fmax(deepest, std::fmax(double(overlapDepth(world.body(pusher), world.body(crate))),
                                               double(overlapDepth(world.body(crate), world.body(wall)))));
    }
    CHECK(!stalled, "шаг с толкателем остановился раньше времени");
    CHECK(deepest < 2 * double(kOverlap), "толкатель вдавил ящик на %.2e м", deepest);
    CHECK(std::fabs(double(coordinate(world, ram)) - 0.55) < 3e-4, "толкатель встал на %.5f м вместо 0,55",
          double(coordinate(world, ram)));
    CHECK(double(world.body(pusher).linearVelocity().length()) < 1e-6 &&
              double(world.body(crate).linearVelocity().length()) < 1e-6,
          "толкатель или ящик у стены движутся: %.2e и %.2e м/с", double(world.body(pusher).linearVelocity().length()),
          double(world.body(crate).linearVelocity().length()));
}

// Демпфер на маховике. Неявная схема даёт ω_n = ω₀ / (1 + h c / I)ⁿ — ближе к точному ω₀ exp(−c t / I),
// чем на процент при h c / I = 1/60.
void damperSlowsFlywheel() {
    Flywheel flywheel(10);
    flywheel.axle.damping = 1 / flywheel.wheel().mass.inverseInertia.y;
    run(flywheel.world, 60);
    const double speed = double(flywheel.wheel().angularVelocity().y);
    CHECK_NEAR(speed, 10 / std::pow(1 + 1.0 / 60, 60), 1e-7);
    CHECK_NEAR(speed, 10 * std::exp(-1.0), 0.1);
}

// Пружина без тяжести, период 1 с: через полпериода груз по другую сторону от положения покоя.
// Пружина в миллион раз жёстче (h ω = 17) не разносит счёт.
void springSwings() {
    for (double stiff : {1.0, 1e6}) {
        Lift slide({1, 0, 0});
        slide.world.gravity = {};
        slide.rail.stiffness = Real(stiff * slide.mass() * 4 * 9.8696044010893586), slide.rail.restPosition = Real(0.1);
        double farthest = 0;
        for (int step = 0; step < 30; ++step) {
            slide.world.step(kFrame);
            farthest = std::fmax(farthest, std::fabs(slide.height() - 0.1));
        }
        CHECK(farthest < 0.1 + 1e-9, "пружина (жёсткость ×%.0e) раскачалась до %.3f м при начальном растяжении 0,1",
              stiff, farthest);
        const double at = slide.height();
        if (stiff == 1) CHECK(at > 0.17 && at < 0.2, "через полпериода груз в %.4f м", at);
        else CHECK_NEAR(at, 0.1, 1e-3);
    }
}

// Пружина с демпфером приводит груз в равновесие m g / k.
void dampedSpringBalancesWeight() {
    Lift lift;
    lift.rail.stiffness = Real(lift.mass() * 9.81 / 0.05);
    lift.rail.damping = Real(2 * lift.mass() * std::sqrt(9.81 / 0.05));
    run(lift.world, 180);
    CHECK_NEAR(lift.height(), -0.05, 1e-6);
}

// Сухое трение вдвое больше веса — груз стоит; вдвое меньше — падает с ускорением g / 2.
void dryFrictionHolds() {
    for (double share : {2.0, 0.5}) {
        Lift lift;
        lift.rail.friction = Real(share * 9.81) / lift.world.bodies()[1].mass.inverseMass;
        run(lift.world, 60);
        CHECK_NEAR(lift.height(), share > 1 ? 0.0 : -9.81 / 4, 1e-6);
    }
}

// Плечо 0,5 м на приводе скорости «ноль» с конечной силой стоит в каждом шаге: прогиб за 2 с меньше 1 мм. K решал
// привод после запертых связей шарнира и раскачивал плечо: за 2 с оно опускалось на 16 см (2026-12-21).
void motorHoldsArmInEveryStep() {
    for (const StepMethod method : kStepMethods)
        for (const Real strength : {Real(100), Real(1000)}) {
            World world = worldOf(method);
            Body support;
            support.position = {0, 2, 0};
            const BodyId anchor = world.addBody(support);
            const BodyId arm = world.addBody(Body::box({0.1, 0.1, 0.1}, 500, {0.5, 2, 0}));
            HingeJoint& hinge = addHinge(world, anchor, arm, {0, 2, 0}, {0, 0, 1});
            hinge.holdSpeed = true, hinge.driveStrength = strength;
            run(world, 120);
            const double sag = 2 - double(world.body(arm).position.y);
            CHECK(sag < 1e-3, "%s, привод %.0f Н·м: плечо опустилось на %.4f м", nameOf(method), double(strength), sag);
        }
}

// Постоянный момент привода τ = 0,5 Н·м раскручивает шар на оси за 1 с до ω = τ t / I, I = 2/5 m r², в каждом шаге. M
// его не прикладывал вовсе (2026-12-21).
void driveForceSpinsInEveryStep() {
    for (const StepMethod method : kStepMethods) {
        World world = worldOf(method);
        Body support;
        support.position = {0, 2, 0};
        const BodyId anchor = world.addBody(support);
        const BodyId wheel = world.addBody(Body::sphere(0.1, 1000, {0, 2, 0}));
        addHinge(world, anchor, wheel, {0, 2, 0}, {0, 0, 1}).driveForce = Real(0.5);
        run(world, 60);
        const double inertia = 0.4 / double(world.body(wheel).mass.inverseMass) * 0.01, spin = 0.5 / inertia;
        const double got = double(world.body(wheel).angularVelocity().z);
        CHECK(std::fabs(got - spin) <= 0.01 * spin, "постоянный привод, %s: ω = %.4f рад/с, ждали %.4f", nameOf(method),
              got, spin);
    }
}

// Груз на привязи в поле тяжести: пружина k = m ω² растянута на g / ω²; отпущенная
// привязь не держит, и груз падает свободно.
void tetherIsSpring() {
    World world;
    const BodyId hand = world.addBody(Body::box({0.1, 0.1, 0.1}, 0, {0, 3, 0}));
    const BodyId load = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0, 2, 0}));
    const double mass = massOf(world.body(load)), omega = 2 * 3.14159265358979323846 * 2;
    TetherJoint& rope = addTether(world, hand, {0, 2.5, 0}, load, {0, 2.1, 0}, Real(mass * omega * omega),
                                  Real(2 * mass * omega));
    run(world, 180);
    CHECK_NEAR(world.body(load).position.y + 0.1, 2.5 - 9.81 / (omega * omega), 1e-4);
    CHECK(world.body(load).linearVelocity().length() < 1e-4, "груз на привязи не успокоился: %.3g м/с",
          double(world.body(load).linearVelocity().length()));
    rope.stiffness = rope.damping = 0;
    const double before = world.body(load).position.y;
    run(world, 30);
    CHECK_NEAR(before - world.body(load).position.y, 0.5 * 9.81 * 0.25, 2e-3);
}

// Привязь столкновений не отменяет. Куб привязан к самому полу, и точка привязи лежит на
// метр ниже его поверхности: пружина тянет куб вниз, пол его держит. Отпущенная привязь
// остаётся в мире, и куб по-прежнему лежит на полу.
void tetherKeepsCollisions() {
    World world;
    const BodyId floor = world.addBody(slab());
    const BodyId cube = world.addBody(Body::box({0.2, 0.2, 0.2}, 1000, {0, 0.2, 0}));
    const double mass = massOf(world.body(cube)), omega = 2 * 3.14159265358979323846 * 3;
    TetherJoint& rope = addTether(world, floor, {0, -1, 0}, cube, {0, 0.2, 0}, Real(mass * omega * omega),
                                  Real(2 * mass * omega));
    run(world, 120);
    CHECK_NEAR(world.body(cube).position.y, 0.2, 1e-4);
    rope.stiffness = rope.damping = 0;
    run(world, 120);
    CHECK_NEAR(world.body(cube).position.y, 0.2, 1e-4);
}

// Привязь с пределом силы тянет куб m вверх за точку в метре над ним. Предел в половину веса куб с пола не поднимает;
// при двойном весе он уходит с ускорением g, хотя сама пружина натянута сильнее, и за 0,2 с проходит g t² / 2. Допуск 5
// %.
void tetherKeepsMaxForce() {
    for (const StepMethod method : kStepMethods) {
        for (const double weights : {0.5, 2.0}) {
            World world = worldOf(method);
            const BodyId floor = world.addBody(slab());
            const BodyId cube = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0, 0.1, 0}));
            run(world, 30);
            const double mass = massOf(world.body(cube)), omega = 2 * 3.14159265358979323846 * 7.5;
            const Vector3 center = world.body(cube).position;
            TetherJoint& hand = addTether(world, floor, center + Vector3{0, 1, 0}, cube, center,
                                          Real(mass * omega * omega), Real(2 * mass * omega));
            hand.maxForce = Real(weights * mass * 9.81);
            run(world, 12);
            const double risen = world.body(cube).position.y - center.y;
            const double expected = weights > 1 ? 0.5 * 9.81 * 0.2 * 0.2 : 0;
            CHECK(std::abs(risen - expected) < 0.05 * 0.5 * 9.81 * 0.2 * 0.2,
                  "предел силы %.1f веса, %s шаг: куб поднялся на %.4f м, ждали %.4f", weights, nameOf(method), risen,
                  expected);
        }
    }
}

} // namespace

void jointForceTests() {
    torqueSpinsFlywheel();
    speedDriveIgnoresWeight();
    driveForceLifts();
    speedDriveReachesAngle();
    pendulumStopsAtLimit();
    limitStopsAnySpeed();
    limitWorksOnShapelessBase();
    sliderStopsAtBothLimits();
    weakDriveYields();
    pusherPressesCrate();
    damperSlowsFlywheel();
    springSwings();
    dampedSpringBalancesWeight();
    dryFrictionHolds();
    motorHoldsArmInEveryStep();
    driveForceSpinsInEveryStep();
    tetherIsSpring();
    tetherKeepsCollisions();
    tetherKeepsMaxForce();
}
