// Колесо и подвеска по формулам, затем машина целиком.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "scenes/Vehicle.hpp"
#include "scenes/WheelBench.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
using namespace kp;
using namespace kp::test;

void wheelLoads() {
    const WheelContact wheel({10000, 100, 500, 300, .8, .4});
    const auto unloaded = wheel.forces(-.01, 2, 1, -2);
    const auto unloading = wheel.forces(.001, -1, 1, -2);
    CHECK_NEAR(unloaded.normal + std::abs(unloaded.longitudinal) + std::abs(unloaded.lateral), 0, 0);
    CHECK_NEAR(unloading.normal + std::abs(unloading.longitudinal) + std::abs(unloading.lateral), 0, 0);
    const auto straight = wheel.forces(.01, 0, .04, 0);
    CHECK_NEAR(straight.normal, 100, 1e-12);
    CHECK_NEAR(straight.longitudinal, -20, 1e-12);
    for (double u : {-2., 0., 2.})
        for (double v : {-2., 0., 2.}) {
            const auto f = wheel.forces(.01, 0, u, v);
            const double ellipse = std::pow(f.longitudinal / 80, 2) + std::pow(f.lateral / 40, 2);
            CHECK_NEAR(ellipse, (u == 0 && v == 0 ? 0. : 1.), 1e-12);
            CHECK(f.longitudinal * u + f.lateral * v <= 0, "positive tire friction power");
        }
    const WheelContact freeRolling({10000, 100, 500, 300, 0, .4});
    const auto ice = freeRolling.forces(.01, 0, 2, 2);
    CHECK_NEAR(ice.longitudinal, 0, 0);
    CHECK_NEAR(ice.lateral, -40, 1e-12);
}

void verticalSuspension(StepMethod method) {
    using namespace wheel_bench;
    World w = build();
    w.method = method;
    constexpr int hz = 480;
    const double rate = std::sqrt(stiffness / mass);
    double error = 0;
    for (int i = 1; i <= hz; ++i) {
        load(w, double(i - 1) / hz);
        w.step(Real(1) / hz);
        CHECK(!w.report().stalled && w.report().unfinished == 0, "suspension unfinished at %d", i);
        const double u = rate * i / hz;
        const double reference = equilibrium + lift * (1 + u) * std::exp(-u);
        error = std::max(error, std::abs(double(w.body(chassis).position.y) - reference));
    }
    const auto n = tire().forces(restHeight - equilibrium, 0, 0, 0).normal;
    std::printf("wheel,fast=%d,static_load_N=%.12g,max_height_error_m=%.12g\n", int(!isExact(method)), n, error);
    CHECK_NEAR(n, mass * gravity, 1e-10);
    CHECK_NEAR(error, 0, 5e-4);
}

using namespace vehicle_demo;

void loadAndLift() {
    World world = build();
    const Real weight = mass * gravity;
    for (size_t i = 0; i < car().wheelCount(); ++i) {
        const auto contact = car().wheel(world, i, {});
        CHECK(contact.ground.body == 0, "колесо %zu должно попасть в дорогу", i);
        CHECK_NEAR(contact.force.y, weight / 4, weight * .001 / 4);
    }
    car().apply(world, {});
    const Body& body = world.body(chassis);
    CHECK_NEAR((body.force - Vector3{0, weight, 0}).length(), 0, weight * .001);
    CHECK_NEAR(body.torque.length(), 0, 1e-8);
    std::printf("vehicle,normal_load_N=%.12g,weight_N=%.12g\n", body.force.y, weight);
    world.body(chassis).position.y += 1;
    for (size_t i = 0; i < car().wheelCount(); ++i) {
        const auto contact = car().wheel(world, i, {4, .35});
        CHECK(!contact.ground && contact.force.lengthSquare() == 0, "колесо %zu передаёт тягу в воздухе", i);
    }
}

void movingRoad() {
    World world = build();
    Body& road = world.body(BodyId{0});
    road = Body::box({24, .25, 24}, 100, {0, -.25, 0});
    road.linearMomentum = (1 / road.mass.inverseMass) * Vector3{0, 0, 1};
    car().apply(world, {});
    const Body& body = world.body(chassis);
    const Vector3 moment = body.torque + road.torque + body.position.cross(body.force) +
                           road.position.cross(road.force);
    CHECK(body.force.z > 0, "движущаяся дорога должна тянуть шасси вперёд");
    CHECK_NEAR((body.force + road.force).length(), 0, 1e-9);
    CHECK_NEAR(moment.length(), 0, 1e-9);
}

void slopeNormal() {
    World world = build();
    Body& road = world.body(BodyId{0});
    road.orientation = Quaternion::fromRotationVector({0, 0, .12});
    const auto contact = car().wheel(world, 1, {});
    CHECK(contact.ground.body == 0, "луч пропустил наклонную опору");
    CHECK_NEAR((contact.ground.normal - road.orientation.rotate({0, 1, 0})).length(), 0, 1e-6);
}

void advance(World& world, VehicleInput input, int ticks) {
    for (int i = 0; i < ticks; ++i) {
        car().apply(world, input);
        world.step(Real(1) / 480);
    }
}

void steeringAndBrake(bool soft) {
    World straight = build(), left = build(), right = build();
    for (World* world : {&straight, &left, &right}) {
        world->method = soft ? StepMethod::Realtime : StepMethod::Exact;
        world->settings.substeps = 1;
    }
    advance(straight, {4, 0}, 360);
    advance(left, {4, -.35}, 360);
    advance(right, {4, .35}, 360);
    const Vector3 a = straight.body(chassis).position, b = left.body(chassis).position,
                  c = right.body(chassis).position;
    CHECK(a.z > 1 && kp::abs(a.x) < .002, "прямой ход x=%.6g z=%.6g м", a.x, a.z);
    CHECK(b.x < -.1 && c.x > .1 && b.z > .5 && c.z > .5, "повороты x=%.6g/%.6g м", b.x, c.x);
    CHECK_NEAR(b.x + c.x, 0, .002);
    advance(straight, {}, 480);
    CHECK(straight.body(chassis).linearVelocity().length() < .10, "машина не затормозила");
    advance(straight, {-3, 0}, 240);
    CHECK(straight.body(chassis).linearVelocity().z < -1, "нет заднего хода");
    std::printf("vehicle,fast=%d,straight_z_m=%.9g,left_x_m=%.9g,right_x_m=%.9g\n", int(soft), a.z, b.x, c.x);
}
// Машину убрали, на её месте стоит другое тело: у колеса нет ни опоры, ни силы.
void wheelOfRemovedCar() {
    World world = build();
    const Vector3 place = world.body(chassis).position;
    CHECK(bool(car().wheel(world, 0, {}).ground), "колесо целой машины не достаёт до дороги");
    world.removeBody(chassis);
    const BodyId other = world.addBody(Body::box({1, 0.2, 1}, 1000, place));
    CHECK(int(other) == int(chassis), "новое тело встало не на место машины");
    const VehicleWheel wheel = car().wheel(world, 0, {});
    CHECK(!wheel.ground && wheel.force.length() == 0, "колесо убранной машины держится за чужое тело");
}

} // namespace

void vehicleTests() {
    wheelLoads();
    for (const StepMethod method : kStepMethods) verticalSuspension(method);
    loadAndLift();
    movingRoad();
    slopeNormal();
    steeringAndBrake(false);
    steeringAndBrake(true);
    wheelOfRemovedCar();
}
