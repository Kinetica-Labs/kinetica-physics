#pragma once
// Общее для проверок: пол, неподвижная опора, название шага и «прошло столько-то кадров».

#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>

namespace kp::test {

inline constexpr Real kFrame = Real(1) / 60; // с
inline constexpr StepMethod kStepMethods[] = {StepMethod::Exact, StepMethod::Realtime};

inline bool isExact(StepMethod method) { return method == StepMethod::Exact; }
inline const char* nameOf(StepMethod method) { return isExact(method) ? "точный" : "основной"; }

inline World worldOf(StepMethod method) {
    World world;
    world.method = method;
    return world;
}
inline World weightless(StepMethod method = StepMethod::Exact) {
    World world = worldOf(method);
    world.gravity = {};
    return world;
}

inline void run(World& world, int frames) {
    for (int frame = 0; frame < frames; ++frame) world.step(kFrame);
}

// Неподвижная плита, верх которой на высоте ноль; half — половина её стороны, м.
inline Body slab(Real half = 5) { return Body::box({half, 0.5, half}, 0, {0, -0.5, 0}); }

// Неподвижный кубик 10 см, к которому крепятся сочленения.
inline Body anchor(Vector3 position = {}) { return Body::box({0.05, 0.05, 0.05}, 0, position); }

inline double massOf(const Body& body) { return 1 / double(body.mass.inverseMass); }

// Энергия движения и высоты всех подвижных тел, Дж.
inline double energyOf(const World& world) {
    double energy = 0;
    for (const Body& body : world.bodies())
        if (!body.hasInfiniteMass())
            energy += double(kineticEnergyOf(body) - world.gravity.dot(body.position) / body.mass.inverseMass);
    return energy;
}

inline double jointGap(const World& world) { return double(world.joints().largestError(world.bodies())); }

} // namespace kp::test
