// Каждый вид сочленения в основном шаге против механики: точка держится, энергия без трения постоянна, у пружины верны
// период и размах, у зацепления — отношение скоростей. Допуски записаны до прогона.

#include "Check.hpp"

#include "joints/PathJoint.hpp"
#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace kp;

namespace {

constexpr Real kFrame = Real(1) / 60;
constexpr double kGravity = 9.81;

World emptyWorld(double gravity) {
    World world;
    world.method = StepMethod::Realtime;
    world.sleeping = false;
    world.gravity = {0, Real(-gravity), 0};
    world.addBody(Body::box({0.05, 0.05, 0.05}, 0, {0, 0, -3}));
    return world;
}

double kineticEnergy(const World& world) {
    double energy = 0;
    for (const Body& body : world.bodies())
        if (!body.isStatic()) energy += double(kineticEnergyOf(body));
    return energy;
}

double energyOf(const World& world) {
    double energy = kineticEnergy(world);
    for (const Body& body : world.bodies())
        if (!body.isStatic()) energy -= double(world.gravity.dot(body.position) / body.mass.inverseMass);
    return energy;
}

// Десять секунд без трения: наибольшее расхождение сочленений и уход энергии в долях наибольшей кинетической.
void keepsEnergy(World world, const char* name, double mostGap, double mostDrift) {
    const double start = energyOf(world);
    double gap = 0, drift = 0, scale = 0;
    for (int frame = 0; frame < 600; ++frame) {
        world.step(kFrame);
        gap = std::max(gap, double(world.joints().largestError(world.bodies())));
        drift = std::max(drift, std::abs(energyOf(world) - start));
        scale = std::max(scale, kineticEnergy(world));
    }
    CHECK(scale > 0.1, "%s: не двигается", name);
    CHECK(gap < mostGap, "%s: расхождение %.3g м", name, gap);
    CHECK(drift < mostDrift * scale, "%s: энергия ушла на %.3g %%", name, 100 * drift / scale);
}

// Груз на стержне падает из горизонтали: load кг на звене в килограмм.
template<class AddJoint> void swings(const char* name, double load, const AddJoint& addJoint) {
    World world = emptyWorld(kGravity);
    const BodyId link = world.addBody(Body::box({0.05, 0.05, 0.05}, 1000, {Real(0.2), 0, 0}));
    const BodyId heavy = world.addBody(Body::box({0.1, 0.1, 0.1}, Real(load / 0.008), {Real(0.5), 0, 0}));
    addJoint(world, BodyId(0), link);
    addWeld(world, link, heavy, {Real(0.35), 0, 0});
    keepsEnergy(world, name, 5e-4, 0.01);
}

void ridesCurve(const char* name, double mass, PathRotation rotation, double hangs) {
    World world = emptyWorld(kGravity);
    const std::vector<Vector3> bowl{{Real(-1.2), Real(0.4), 0},
                                    {Real(-0.8), Real(-0.3), 0},
                                    {0, Real(-0.8), 0},
                                    {Real(0.8), Real(-0.3), 0},
                                    {Real(1.2), Real(0.4), 0}};
    const Vector3 start = bowl[3];
    const BodyId cart = world.addBody(Body::box({0.1, 0.05, 0.05}, Real(mass / 0.002), start - Vector3{0, Real(hangs), 0}));
    addPathJoint(world, BodyId(0), cart, start, bowl).rotation = rotation;
    keepsEnergy(world, name, 5e-4, 0.01);
}

// Груз на пружине без демпфера: период 2π √(m / k), размах через двадцать секунд прежний.
void springKeepsSwinging(double stiffness, double mass, bool isTether) {
    constexpr double kReach = 0.1, kSeconds = 20;
    World world = emptyWorld(0);
    const BodyId load = world.addBody(Body::box({0.1, 0.1, 0.1}, Real(mass / 0.008)));
    if (isTether)
        addTether(world, BodyId(0), {}, load, {}, Real(stiffness), 0);
    else
        addSlider(world, BodyId(0), load, {}, {1, 0, 0}).stiffness = Real(stiffness);
    world.body(load).position.x = Real(kReach);

    int crossings = 0;
    double before = kReach, first = 0, last = 0, reach = 0;
    for (int frame = 1; frame <= int(60 * kSeconds); ++frame) {
        world.step(kFrame);
        const double now = double(world.body(load).position.x);
        if ((now < 0) != (before < 0)) {
            last = frame - now / (now - before);
            if (!crossings++) first = last;
        }
        if (frame > 60 * kSeconds * 0.9) reach = std::max(reach, std::abs(now));
        before = now;
    }
    const double period = 2 * (last - first) / 60 / (crossings - 1);
    const double wanted = 2 * 3.14159265358979 * std::sqrt(mass / stiffness);
    CHECK(std::abs(period / wanted - 1) < 0.01, "пружина %g Н/м, %g кг: период %.4f с, верно %.4f", stiffness, mass, period, wanted);
    CHECK(reach > 0.98 * kReach && reach < 1.01 * kReach, "пружина %g Н/м, %g кг: размах %.4f м из %.1f", stiffness, mass, reach, kReach);
}

// Балку из шести сваренных брусков дёргают за конец привязью, как мышью в окне, и держат: прогиба нет.
void weldedBeamStaysStraight(Vector3 pull) {
    constexpr double kHertz = 8, kHalf = 0.1;
    World world = emptyWorld(kGravity);
    BodyId last = BodyId(0);
    for (int i = 0; i < 6; ++i) {
        const BodyId link = world.addBody(Body::box({Real(kHalf), 0.03, 0.03}, 1000, {Real(kHalf * (1 + 2 * i)), 0, 0}));
        addWeld(world, last, link, {Real(2 * kHalf * i), 0, 0});
        last = link;
    }
    const Vector3 rest = world.body(last).position;
    const double omega = 2 * 3.14159265358979 * kHertz, mass = 1 / double(world.body(last).mass.inverseMass);
    TetherJoint& hand = addTether(world, BodyId(0), rest, last, rest, Real(mass * omega * omega), Real(2 * mass * omega));
    double bend = 0;
    for (int frame = 0; frame < 60; ++frame) {
        hand.anchorA = world.body(BodyId(0)).pose().localPoint(rest + Real(std::min(1.0, frame / 6.0)) * pull);
        world.step(kFrame);
        bend = std::max(bend, double((world.body(last).position - rest).length()));
    }
    CHECK(bend < 1e-4, "сварная балка под рывком (%g, %g) м: прогиб %.3g м", double(pull.y), double(pull.z), bend);
}

// Демпфер c на массе m: скорость убывает как e^(−c t / m).
void damperStops() {
    World world = emptyWorld(0);
    const BodyId load = world.addBody(Body::box({0.1, 0.1, 0.1}, 125));
    addSlider(world, BodyId(0), load, {}, {1, 0, 0}).damping = 1;
    world.body(load).linearMomentum = {1, 0, 0};
    for (int frame = 0; frame < 60; ++frame) world.step(kFrame);
    CHECK_NEAR(double(world.body(load).linearVelocity().x), std::exp(-1.0), 0.01 * std::exp(-1.0));
}

// Постоянный момент раскручивает пару шестерён до 200 рад/с: предела скорости у колёс нет.
void gearsSpinUp() {
    constexpr double kRate = 40, kSeconds = 5;
    World world = emptyWorld(0);
    const Vector3 shaft{0, 1, 0};
    const BodyId wheel = world.addBody(Body::cylinder(Real(0.02), Real(0.2), 200, {Real(0.35), 0, 0}));
    const BodyId pinion = world.addBody(Body::cylinder(Real(0.02), Real(0.1), 800));
    addHinge(world, BodyId(0), pinion, {}, shaft);
    addHinge(world, BodyId(0), wheel, world.body(wheel).position, shaft);
    addGear(world, wheel, pinion, shaft, 40, 20);
    const Real inertia = 1 / world.body(pinion).mass.inverseInertia.y + 1 / world.body(wheel).mass.inverseInertia.y / 4;
    for (int frame = 0; frame < int(60 * kSeconds); ++frame) {
        applyTorque(world.body(pinion), (Real(kRate) * inertia) * shaft);
        world.step(kFrame);
    }
    CHECK_NEAR(double(world.body(pinion).angularVelocity().y), kRate * kSeconds, 0.001 * kRate * kSeconds);
    CHECK_NEAR(double(world.body(wheel).angularVelocity().y), -kRate * kSeconds / 2, 0.001 * kRate * kSeconds);
}

} // namespace

void jointKindsTests() {
    for (const double load : {1.0, 100.0}) {
        swings("кардан", load, [](World& w, BodyId a, BodyId b) { addCardan(w, a, b, {}, {1, 0, 0}, {0, 0, 1}); });
        for (const double hangs : {0.0, 0.1}) {
            ridesCurve("бусина", load, PathRotation::Free, hangs);
            ridesCurve("груз без поворота", load, PathRotation::Fixed, hangs);
            ridesCurve("вагонетка", load, PathRotation::FollowPath, hangs);
        }
    }
    swings("тяга", 1, [](World& w, BodyId a, BodyId b) { addDistance(w, a, {}, b, {Real(0.15), 0, 0}); });
    for (const bool isTether : {false, true}) {
        springKeepsSwinging(100, 1, isTether);
        springKeepsSwinging(10000, 100, isTether);
    }
    for (const Vector3 pull : {Vector3{0, -1, 0}, Vector3{0, -2, 0}, Vector3{0, 0, 2}, Vector3{0, -4, 4}})
        weldedBeamStaysStraight(pull);
    damperStops();
    gearsSpinUp();
}
