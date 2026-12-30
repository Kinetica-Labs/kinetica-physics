#include "SoftJoint.hpp"

#include <algorithm>

namespace kp {

SoftJoint::SoftJoint(const Bond& bond, const StepArray<SolverBody>& states, Real& impulse)
    : m_bond(bond), m_impulse(&impulse) {
    // Пружина без жёсткости и затухания не действует; её податливость 1 / (h² k + h c) была бы бесконечной.
    if (bond.soft && bond.stiffness == 0 && bond.damping == 0) {
        impulse = 0;
        return;
    }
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

    Real change;
    if (isSpring(h, soft)) change = springChange(speed, h);
    else if (m_bond.driven) change = driveChange(speed, h);
    else if (m_bond.oneSided) change = limitChange(speed, withBias, h, soft, pushSpeed);
    else change = lockChange(speed, withBias ? soft : Softness::rigid());

    *m_impulse += change;
    push(states, change);
}

// Насколько пружина уступает импульсу, если решать её неявно: γ = 1 / (h² k + h c), 1/кг.
Real SoftJoint::springGive(Real h) const { return 1 / (h * h * m_bond.stiffness + h * m_bond.damping); }

// Пружину жёстче запертой связи (дерево, сталь) проходы не решат и разнесут тела: её они держат как запертую.
bool SoftJoint::isSpring(Real h, const Softness& soft) const {
    return m_bond.soft && springGive(h) * m_mass * soft.massScale >= soft.impulseScale;
}

Real SoftJoint::springChange(Real speed, Real h) const {
    const Real give = springGive(h);
    return -(speed + give * h * m_bond.stiffness * m_bond.stretch + give * *m_impulse) / (1 / m_mass + give);
}

// Привод ведёт связь к своей скорости, но не сильнее strength.
Real SoftJoint::driveChange(Real speed, Real h) const {
    const Real most = m_bond.strength * h;
    const Real wanted = *m_impulse - m_mass * (speed - m_bond.speed);
    return std::max(-most, std::min(most, wanted)) - *m_impulse;
}

// Предел хода только толкает. До него ещё gap метров — столько и можно пройти за подшаг.
Real SoftJoint::limitChange(Real speed, bool withBias, Real h, const Softness& soft, Real pushSpeed) const {
    const Real gap = m_bond.gap;
    const Softness s = withBias && gap <= 0 ? soft : Softness::rigid();
    const Real bias = gap > 0 ? gap / h : std::max(s.massScale * s.biasRate * gap, -pushSpeed);
    const Real wanted = *m_impulse - m_mass * (s.massScale * speed + bias) - s.impulseScale * *m_impulse;
    return std::max(wanted, Real(0)) - *m_impulse;
}

Real SoftJoint::lockChange(Real speed, const Softness& s) const {
    const Real error = m_bond.soft ? m_bond.stretch : m_bond.error;
    return -m_mass * s.massScale * (speed + s.biasRate * error) - s.impulseScale * *m_impulse;
}

} // namespace kp
