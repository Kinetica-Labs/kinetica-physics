#pragma once
// Скорость изменения импульсов тела на отрезке шага: сила и момент, включая реакции опоры.

#include "dynamics/Integrator.hpp"
#include "memory/StepMemory.hpp"

#include <vector>

namespace kp {

struct Rate {
    Vector3 force, torque;
};

// Тела с импульсами середины отрезка h при силах rates.
inline std::vector<Body> middleOf(std::vector<Body> bodies, const StepArray<Rate>& rates, Real h) {
    for (size_t i = 0; i < bodies.size(); ++i) {
        bodies[i].linearMomentum += (h / 2) * rates[i].force;
        bodies[i].angularMomentum += (h / 2) * rates[i].torque;
    }
    return bodies;
}

// Те же тела в его конце.
inline std::vector<Body> endOf(std::vector<Body> bodies, const StepArray<Rate>& rates, Real h) {
    for (size_t i = 0; i < bodies.size(); ++i) bodies[i] = bodyAfter(bodies[i], rates[i].force, rates[i].torque, h);
    return bodies;
}

} // namespace kp
