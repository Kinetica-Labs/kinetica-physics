// Эталон для test_kphysics.py: та же сцена прямо на C++. Печатает положение, поворот и скорости каждого тела так, что
// ни один бит не теряется (%a). Аргумент — exact или realtime.

#include <kphysics.hpp>

#include <cstdio>
#include <cstring>
#include <vector>

using namespace kp;

namespace {

Body ofMass(Real mass, Body (*make)(Real density)) { return make(mass * make(1).mass.inverseMass); }

void print(Vector3 v) { std::printf("%a %a %a ", double(v.x), double(v.y), double(v.z)); }

World scene(StepMethod method) {
    World world;
    world.method = method;
    world.addBody(Body::box({10, 0.5, 10}, 0, {0, -0.5, 0}));

    // Столбик из трёх кубов и шар, который в него летит.
    for (const Real height : {0.5, 1.5, 2.5})
        world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, height, 0}));
    Body ball = ofMass(700, [](Real density) { return Body::sphere(0.3, density, {-4, 2, 0.1}); });
    ball.linearMomentum = (1 / ball.mass.inverseMass) * Vector3{9, 1, 0};
    ball.restitution = 0.5;
    world.addBody(ball);

    // Капсула, цилиндр и пирамида падают рядом.
    world.addBody(ofMass(50, [](Real density) { return Body::capsule(0.4, 0.2, density, {3, 2, 3}); }));
    world.addBody(ofMass(80, [](Real density) { return Body::cylinder(0.5, 0.3, density, {-3, 2, 3}); }));
    world.addBody(ofMass(20, [](Real density) {
        return Body::hull({{0, 1, 0}, {0.5, 0, 0.5}, {-0.5, 0, 0.5}, {0, 0, -0.5}}, density, {3, 1, -3});
    }));

    // Дверь на шарнире с мотором.
    const BodyId post = world.addBody(Body::box({0.05, 1, 0.05}, 0, {5, 3, 0}));
    const Body leaf = ofMass(10, [](Real density) { return Body::box({0.5, 0.5, 0.05}, density, {5.6, 3, 0}); });
    const BodyId door = world.addBody(leaf);
    HingeJoint& hinge = addHinge(world, post, door, {5, 3, 0}, {0, 1, 0});
    hinge.holdSpeed = true;
    hinge.driveSpeed = 2;
    hinge.driveStrength = 30;
    return world;
}

} // namespace

int main(int count, char** arguments) {
    const bool isExact = count > 1 && std::strcmp(arguments[1], "exact") == 0;
    World world = scene(isExact ? StepMethod::Exact : StepMethod::Realtime);
    for (int frame = 0; frame < 120; ++frame) world.step(1.0 / 60);
    for (const Body& body : world.bodies()) {
        const Quaternion q = body.orientation;
        print(body.position);
        std::printf("%a ", double(q.w));
        print({q.x, q.y, q.z});
        print(body.linearVelocity());
        print(body.angularVelocity());
        std::printf("\n");
    }
    return 0;
}
