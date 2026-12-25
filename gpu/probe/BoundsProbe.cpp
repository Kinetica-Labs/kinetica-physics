// G1 плана research/gpu.md: бруски досягаемости всех тел на карте (ядро reachBounds) против PairFinder на CPU —
// побайтно; тела стандартных сцен после 30 кадров и случайные тела всех четырёх форм; время одного ядра CPU и карты.

#include "Device.h"
#include "ShapeTable.h"
#include "Timing.h"

#include <collision/ContactPair.h>
#include "collision/broadphase/ReachBounds.h"
#include "../../examples/scenes/StandardScenes.h"

#include <cstdio>
#include <cstring>

namespace kp::gpu {
namespace {

constexpr Real kH = Real(1) / 240, kSlack = Real(1e-3);
const Vector3 kGravity{0, Real(-9.81), 0};

struct BoundsInput {
    std::vector<Body> bodies;
    std::vector<Real> fastest; // наибольшая скорость точки, как в PairFinder (speedsOf)
    void add(const Body& body) { bodies.push_back(body), fastest.push_back(maxPointSpeed(body) + forcedSpeedGain(body, kH)); }
};

// Тот же вызов, что у PairFinder (reachBounds в PairFinder.cpp).
std::vector<Bounds> hostBounds(const BoundsInput& input) {
    std::vector<Bounds> out(input.bodies.size());
    for (size_t i = 0; i < out.size(); ++i) {
        const Body& body = input.bodies[i];
        if (!body.shape) continue;
        const ConvexShape& shape = *body.shape;
        out[i] = reachBoundsOf(body.position, body.pose().orientation, shape.radius, [&](Vector3 d) { return shape.support(d); }, input.fastest[i],
                               kGravity, kH, kContactDistance, kSlack);
    }
    return out;
}

BoundsInput sceneInput() {
    BoundsInput input;
    for (const StandardScene& scene : standardScenes()) {
        World world = scene.build();
        world.method = StepMethod::Realtime;
        for (int frame = 0; frame < 30; ++frame) {
            if (scene.control) scene.control(world, frame / 60.0);
            world.step(1 / 60.0);
        }
        for (const Body& body : world.bodies()) input.add(body);
    }
    return input;
}

// Случайные тела по очереди четырёх форм; поворот и импульсы — от счётчика, без генератора библиотеки.
BoundsInput randomInput(int count) {
    BoundsInput input;
    for (int i = 0; i < count; ++i) {
        const Real a = Real((i * 7919) % 1000) / 1000, b = Real((i * 104729) % 997) / 997, c = Real((i * 1299709) % 991) / 991;
        const Vector3 at{40 * a, 40 * b, 40 * c};
        Body body = i % 4 == 0 ? Body::sphere(Real(0.3), 1, at) : i % 4 == 1 ? Body::capsule(Real(0.4), Real(0.2), 1, at)
                  : i % 4 == 2 ? Body::cylinder(Real(0.3), Real(0.25), 1, at) : Body::box({Real(0.5), Real(0.3), Real(0.2)}, 1, at);
        body.orientation = Quaternion{a - Real(0.5), b - Real(0.5), c - Real(0.5), Real(0.3)}.unit();
        body.linearMomentum = {10 * (b - a), 10 * (c - b), 10 * (a - c)}, body.angularMomentum = {a, b, c};
        input.add(body);
    }
    return input;
}

// Бруски на карте и на CPU; печать времени; число тел, у которых брусок различается.
int probeBounds(const Device& device, const BoundsInput& input, const char* title) {
    const ShapeTable table = ShapeTable::of(input.bodies);
    std::vector<MotionState> motion(input.bodies.begin(), input.bodies.end());
    std::vector<Bounds> cpu, gpu(input.bodies.size());
    const double hostMicro = fastest(5, [&] { cpu = hostBounds(input); });
    DeviceArray<MotionState> bodies(device, motion.size());
    DeviceArray<int> shapeOf(device, table.shapeOf.size());
    DeviceArray<ShapeData> shapes(device, table.shapes.size());
    DeviceArray<Vector3> vertices(device, table.vertices.size());
    DeviceArray<Real> fastestSpeed(device, input.fastest.size());
    DeviceArray<Bounds> out(device, gpu.size());
    bodies.upload(motion), shapeOf.upload(table.shapeOf), shapes.upload(table.shapes), vertices.upload(table.vertices);
    fastestSpeed.upload(input.fastest), out.upload(gpu);
    int count = int(motion.size());
    Vector3 gravity = kGravity;
    Real h = kH, contactDistance = kContactDistance, slack = kSlack;
    void* arguments[] = {bodies.argument(), shapeOf.argument(), shapes.argument(), vertices.argument(), fastestSpeed.argument(), &count, &gravity, &h,
                         &contactDistance, &slack, out.argument()};
    const Function kernel = device.function("reachBounds");
    const double kernelMicro = fastest(5, [&] { device.launch(kernel, count, arguments), device.synchronize(); });
    out.download(gpu);
    int differing = 0;
    for (size_t i = 0; i < gpu.size(); ++i) differing += std::memcmp(&cpu[i], &gpu[i], sizeof(Bounds)) != 0;
    std::printf("G1 %-9s тел %6d, форм %5zu: CPU %9.1f мкс, ядро %8.1f мкс, брусков различается %d\n", title, count, table.shapes.size(), hostMicro,
                kernelMicro, differing);
    return differing;
}

} // namespace

int probeBounds(const Device& device) {
    int differing = probeBounds(device, sceneInput(), "сцены");
    for (int count : {1015, 10000, 50000}) differing += probeBounds(device, randomInput(count), "случайные");
    std::printf("G1: %s\n", differing == 0 ? "да — бруски досягаемости на карте бит в бит как на CPU" : "нет — бруски различаются");
    return differing;
}

} // namespace kp::gpu
