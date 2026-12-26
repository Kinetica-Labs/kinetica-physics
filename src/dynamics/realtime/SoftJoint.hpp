#pragma once
// Одна связь сочленения в шаге с постоянной ценой кадра: мягкая поправка нарушения на первом проходе,
// чистая скорость на втором.

#include "Softness.hpp"
#include "SolverBody.hpp"

#include "joints/Bond.hpp"
#include "memory/StepMemory.hpp"

namespace kp {

class SoftJoint {
public:
    // impulse — место накопленного импульса связи; оно переживает кадр.
    SoftJoint(const Bond& bond, const StepArray<SolverBody>& states, Real& impulse);
    const Bond& bond() const { return m_bond; }
    void warmStart(StepArray<SolverBody>& states) const;
    void solve(StepArray<SolverBody>& states, bool withBias, Real h, const Softness& soft, Real pushSpeed);

private:
    Real speed(const StepArray<SolverBody>& states) const;
    void push(StepArray<SolverBody>& states, Real impulse) const;

    Real springGive(Real h) const;
    bool isSpring(Real h, const Softness& soft) const;
    // На сколько изменить накопленный импульс, Н·с, при скорости связи speed.
    Real springChange(Real speed, Real h) const;
    Real driveChange(Real speed, Real h) const;
    Real limitChange(Real speed, bool withBias, Real h, const Softness& soft, Real pushSpeed) const;
    Real lockChange(Real speed, const Softness& s) const;

    Bond m_bond;
    Real m_mass = 0; // 1 / отклик вдоль линии; ноль — линия ни на что не действует
    Real* m_impulse;
};

} // namespace kp
