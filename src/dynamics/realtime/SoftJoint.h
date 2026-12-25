#pragma once
// Одна связь сочленения в шаге с постоянной ценой кадра: мягкая поправка нарушения на первом проходе,
// чистая скорость на втором.

#include "Softness.h"
#include "SolverBody.h"

#include <joints/Bond.h>
#include <math/StepMemory.h>

namespace kp {

class SoftJoint {
public:
    // impulse — место накопленного импульса связи; оно переживает кадр.
    SoftJoint(const Bond& bond, const StepArray<SolverBody>& states, Real& impulse);
    const Bond& bond() const { return m_bond; }
    bool responds() const { return m_mass > 0; }
    void warmStart(StepArray<SolverBody>& states) const;
    void solve(StepArray<SolverBody>& states, bool withBias, Real h, const Softness& soft, Real pushSpeed);

private:
    Real speed(const StepArray<SolverBody>& states) const;
    void push(StepArray<SolverBody>& states, Real impulse) const;

    Bond m_bond;
    Real m_mass = 0; // 1 / отклик вдоль линии; ноль — линия ни на что не действует
    Real* m_impulse;
};

} // namespace kp
