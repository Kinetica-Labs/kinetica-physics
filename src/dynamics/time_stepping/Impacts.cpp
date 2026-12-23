#include "Impacts.h"

namespace kp {
namespace {

// Скорость расхождения точек тел вдоль нормали, м/с: меньше нуля — сходятся.
Real normalSpeed(Vector3 n, Vector3 rA, Vector3 rB, const SolverBody& a, const SolverBody& b) {
    return n.dot(b.v + b.w.cross(rB) - a.v - a.w.cross(rA));
}

} // namespace

bool Impacts::strike(const SoftContact& contact, StepArray<SolverBody>& states) const {
    SolverBody &a = states[size_t(contact.m_a)], &b = states[size_t(contact.m_b)];
    if (contact.m_restitution == 0 || a.inverseMass == 0 || b.inverseMass == 0) return false;
    bool struck = false;
    for (const SoftContact::Point& p : contact.m_points) {
        const Real speed = normalSpeed(contact.m_normal, p.rA, p.rB, a, b);
        if (speed > -bounceSpeed || p.gap + h * speed > 0) continue;
        SolverBody::push(a, b, p.rA, p.rB, (-(1 + contact.m_restitution) * speed * p.normalMass) * contact.m_normal);
        struck = true;
    }
    return struck;
}

void Impacts::propagate(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states) const {
    bool struck = false, again = true;
    for (int sweep = 0; sweep < sweeps && again; ++sweep) {
        again = false;
        for (const SoftContact& contact : contacts) again |= strike(contact, states);
        struck |= again;
    }
    if (!struck) return;
    for (SoftContact& contact : contacts)
        for (SoftContact::Point& p : contact.m_points)
            p.approach = normalSpeed(contact.m_normal, p.rA, p.rB, states[size_t(contact.m_a)], states[size_t(contact.m_b)]);
}

} // namespace kp
