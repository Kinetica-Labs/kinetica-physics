#pragma once
// Решение собранной системы решателя контактов разом: нормали, трение покоящихся пар и связи — одной
// линейной задачей дополнительности перебором активного набора (ActiveSet.hpp), со срывом пар по
// Кулону и упором приводов в предел силы.

#include "memory/StepMemory.hpp"
#include "PairFriction.hpp"

namespace kp {

class CoupledSolve {
public:
    CoupledSolve(ContactRows& state, PairFriction& friction) : m_state(state), m_friction(friction) {}

    // centre — импульсы, к которым тянет добавка kProximal; пустой берёт нынешние и остаётся у вызывающего.
    Real solveTogether(const ContactSystem& system, const StepArray<Real>& goal, StepArray<Real>& centre);
    Real residual(const ContactSystem& system, const StepArray<Real>& goal) const;

private:
    using Row = ContactRows::Row;
    using Pair = ContactRows::Pair;
    using Slip = ContactRows::Slip;
    using Response = ContactRows::Response;
    using Line = ContactRows::Line;
    using Entry = ContactSystem::Entry;
    using System = ContactSystem;

    // Части solveTogether: начальные импульсы и цели, неизвестные, свободные члены, срыв пар
    // по Кулону, упор приводов, приложение ответа.
    void startTogether(const System& system, const StepArray<Real>& goal, StepArray<Real>& current,
                       StepArray<Real>& target) const;
    StepArray<char> unknownsOf(const System& system) const;
    StepArray<Real> freeTerms(const System& system, const StepArray<char>& unknown, const StepArray<Real>& current,
                              const StepArray<Real>& target, const StepArray<Real>& centre) const;
    bool releaseSlipping(const System& system, const StepArray<Real>& force);
    bool releaseDrives(const System& system, const StepArray<char>& unknown, StepArray<Real>& current,
                       const StepArray<Real>& target, const StepArray<Real>& force);
    Real applyTogether(const System& system, const StepArray<Real>& force);

    ContactRows& m_state;
    PairFriction& m_friction;
};

} // namespace kp
