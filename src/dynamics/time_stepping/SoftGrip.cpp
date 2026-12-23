#include "SoftGrip.h"

namespace kp {

IslandGrip SoftGrip::gather(const StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states, const StepArray<Row>& rows, Real since) {
    StepArray<IslandGrip::Press> presses;
    StepArray<IslandGrip::Patch> patches;
    for (size_t i = 0; i < rows.size(); ++i) {
        const SoftContact& contact = contacts[rows[i].contact];
        const SoftContact::NormalRow row = contact.normalRow(rows[i].point);
        presses.push_back({{rows[i].a, rows[i].b, row.normal, row.rA.cross(row.normal), row.rB.cross(row.normal)}, row.impulse, rows[i].excess, contact.m_points[rows[i].point].lever});
        if (i == 0 || rows[i - 1].contact != rows[i].contact) patches.push_back(patchOf(contact, states, i, since));
        patches.back().end = i + 1;
    }
    return {std::move(presses), std::move(patches)};
}

// Площадка контакта, чья первая точка в задаче — place.
IslandGrip::Patch SoftGrip::patchOf(const SoftContact& contact, const StepArray<SolverBody>& states, size_t place, Real since) {
    CentreFriction::Frame at = contact.frame();
    const CentreFriction::Carried kept = contact.m_friction.carried(at);
    const SolverBody &a = states[size_t(contact.m_a)], &b = states[size_t(contact.m_b)];
    at.ahead = contact.touch().slipChange(a, b, since);
    const Vector3 slip = at.slip(a, b);
    return {place, place, at, contact.m_friction.coefficient, {kept.rubbed.dot(at.tangent1), kept.rubbed.dot(at.tangent2)},
            {slip.dot(at.tangent1), slip.dot(at.tangent2)}, kept.twist, at.normal.dot(b.w - a.w)};
}

void SoftGrip::solve(Span<Body> bodies, int iterations) {
    m_grip.solve(bodies, iterations);
    for (size_t i = 0; i < m_rows.size(); ++i) m_contacts[m_rows[i].contact].setNormalImpulse(m_states, m_rows[i].point, m_grip.impulse(i));
    for (size_t p = 0, i = 0; i < m_rows.size(); i = m_grip.patch(p++).end) {
        SoftContact& contact = m_contacts[m_rows[i].contact];
        const IslandGrip::Patch& was = m_grip.patch(p);
        contact.m_friction.add(m_states[size_t(contact.m_a)], m_states[size_t(contact.m_b)], was.at, m_grip.rub(p) - was.rub, m_grip.twist(p) - was.twist);
    }
}

} // namespace kp
