#pragma once

#include <body/Body.h>
#include <dynamics/time_stepping/SolverBody.h>
#include <math/StepMemory.h>

#include <vector>

namespace kp::step_motion {

// Приложенная сила действует в течение h секунд: Δv = h F / m, Δω = h I⁻¹ τ.
inline void applyForces(StepArray<SolverBody>& states, const std::vector<Body>& bodies, Vector3 gravity, Real h) {
    for (size_t i = 0; i < states.size(); ++i) {
        if (states[i].inverseMass <= 0) continue;
        states[i].v = (1 / (1 + h * bodies[i].linearDamping)) * states[i].v + h * gravity;
        states[i].w = (1 / (1 + h * bodies[i].angularDamping)) * states[i].w;
        if (!isForced(bodies[i])) continue;
        states[i].v += (h * states[i].inverseMass) * bodies[i].force;
        states[i].w += h * states[i].spinFrom(bodies[i].torque);
    }
}

} // namespace kp::step_motion
