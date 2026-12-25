#include "SoftJoint.h"

#include <algorithm>

namespace kp {

SoftJoint::SoftJoint(const Bond& bond, const StepArray<SolverBody>& states, Real& impulse)
    : m_bond(bond), m_impulse(&impulse) {
    const SolverBody& a = states[bond.a];
    const SolverBody& b = states[bond.b];
    const Real response = (a.inverseMass + b.inverseMass) * bond.linear.dot(bond.linear) +
                          bond.angularA.dot(a.spinFrom(bond.angularA)) + bond.angularB.dot(b.spinFrom(bond.angularB));
    if (response > 0) m_mass = 1 / response;
}

Real SoftJoint::speed(const StepArray<SolverBody>& states) const {
    const SolverBody& a = states[m_bond.a];
    const SolverBody& b = states[m_bond.b];
    return m_bond.linear.dot(b.v - a.v) + m_bond.angularB.dot(b.w) - m_bond.angularA.dot(a.w);
}

void SoftJoint::push(StepArray<SolverBody>& states, Real impulse) const {
    SolverBody& a = states[m_bond.a];
    SolverBody& b = states[m_bond.b];
    a.v -= (a.inverseMass * impulse) * m_bond.linear;
    a.w -= a.spinFrom(impulse * m_bond.angularA);
    b.v += (b.inverseMass * impulse) * m_bond.linear;
    b.w += b.spinFrom(impulse * m_bond.angularB);
}

void SoftJoint::warmStart(StepArray<SolverBody>& states) const {
    if (m_mass > 0) push(states, *m_impulse);
}

void SoftJoint::solve(StepArray<SolverBody>& states, bool withBias, Real h, const Softness& soft, Real pushSpeed) {
    if (m_mass == 0) return;
    const Real speed = this->speed(states);
    Real& impulse = *m_impulse;
    Real change;
    if (m_bond.soft) { // пружина с демпфером, неявно: γ = 1 / (h² k + h c)
        const Real give = 1 / (h * h * m_bond.stiffness + h * m_bond.damping);
        change = -(speed + give * h * m_bond.stiffness * m_bond.stretch + give * impulse) / (1 / m_mass + give);
    } else if (m_bond.driven) {
        const Real limit = m_bond.strength * h;
        const Real wanted = impulse - m_mass * (speed - m_bond.speed);
        change = std::max(-limit, std::min(limit, wanted)) - impulse;
    } else if (m_bond.oneSided) {
        const Softness s = withBias && m_bond.gap <= 0 ? soft : Softness::rigid();
        const Real bias = m_bond.gap > 0 ? m_bond.gap / h
                                         : std::max(s.massScale * s.biasRate * m_bond.gap, -pushSpeed);
        const Real wanted = impulse - m_mass * (s.massScale * speed + bias) - s.impulseScale * impulse;
        change = std::max(wanted, Real(0)) - impulse;
    } else {
        const Softness s = withBias ? soft : Softness::rigid();
        change = -m_mass * s.massScale * (speed + s.biasRate * m_bond.error) - s.impulseScale * impulse;
    }
    impulse += change;
    push(states, change);
}
} // namespace kp
