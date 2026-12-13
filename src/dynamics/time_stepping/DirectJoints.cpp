#include <math/StepMemory.h>
#include <dynamics/time_stepping/DirectJoints.h>

#include <algorithm>

namespace kp {

void DirectJoints::clear() {
    m_bonds.clear(), m_impulses.clear();
    m_lower = {};
    m_skipped.clear();
}

void DirectJoints::add(const Bond& bond, Real* impulse) { m_bonds.push_back(bond), m_impulses.push_back(impulse); }

void DirectJoints::assemble(const StepArray<SolverBody>& states) {
    if (m_bonds.empty()) return;
    // Связи одного тела: строка i матрицы начинается с самой ранней связи, с которой у неё есть
    // общее подвижное тело.
    m_onBody.resize(states.size());
    // Соседние острова используют один рабочий массив. Очищаем только участников этой системы.
    for (const Bond& row : m_bonds) {
        m_onBody[size_t(row.a)].clear();
        m_onBody[size_t(row.b)].clear();
    }
    for (size_t i = 0; i < m_bonds.size(); ++i) {
        const Bond& bond = m_bonds[i];
        int leftmost = int(i);
        for (int body : {bond.a, bond.b})
            if (states[size_t(body)].inverseMass > 0 && !m_onBody[size_t(body)].empty()) leftmost = std::min(leftmost, m_onBody[size_t(body)].front());
        m_lower.addRow(leftmost);
        for (int body : {bond.a, bond.b}) {
            const SolverBody& state = states[size_t(body)];
            if (state.inverseMass == 0) continue;
            // Единичный импульс вдоль связи i: телу b — плюс, телу a — минус.
            const Real sign = body == bond.b ? Real(1) : Real(-1);
            const Vector3 velocity = (sign * state.inverseMass) * bond.linear, spin = sign * state.spinFrom(body == bond.b ? bond.angularB : bond.angularA);
            for (int j : m_onBody[size_t(body)]) {
                const Bond& other = m_bonds[size_t(j)];
                const bool isB = body == other.b;
                m_lower.at(int(i), j) += (isB ? Real(1) : Real(-1)) * (other.linear.dot(velocity) + (isB ? other.angularB : other.angularA).dot(spin));
            }
            m_lower.at(int(i), int(i)) += sign * (bond.linear.dot(velocity) + (body == bond.b ? bond.angularB : bond.angularA).dot(spin));
            if (body != bond.a || bond.a != bond.b) m_onBody[size_t(body)].push_back(int(i));
        }
    }
    factorCholesky(m_lower, m_skipped);
}

void DirectJoints::push(size_t row, StepArray<SolverBody>& states, Real impulse) const {
    const Bond& bond = m_bonds[row];
    SolverBody &a = states[size_t(bond.a)], &b = states[size_t(bond.b)];
    if (a.inverseMass != 0) a.v -= (a.inverseMass * impulse) * bond.linear, a.w -= a.spinFrom(impulse * bond.angularA);
    if (b.inverseMass != 0) b.v += (b.inverseMass * impulse) * bond.linear, b.w += b.spinFrom(impulse * bond.angularB);
}

void DirectJoints::warmStart(StepArray<SolverBody>& states) const {
    for (size_t i = 0; i < m_bonds.size(); ++i) push(i, states, *m_impulses[i]);
}

void DirectJoints::solve(StepArray<SolverBody>& states, Real correction, Real h) const {
    if (m_bonds.empty()) return;
    StepArray<Real> change(m_bonds.size());
    for (size_t i = 0; i < m_bonds.size(); ++i) {
        const Bond& bond = m_bonds[i];
        const SolverBody &a = states[size_t(bond.a)], &b = states[size_t(bond.b)];
        // Привод с неограниченной силой — та же связь, только скорость вдоль неё не ноль, а заданная.
        change[i] = -(bond.linear.dot(b.v - a.v) + bond.angularB.dot(b.w) - bond.angularA.dot(a.w) + (bond.driven ? -bond.speed : correction * bond.error / h));
    }
    solveResponse(change);
    for (size_t i = 0; i < m_bonds.size(); ++i) *m_impulses[i] += change[i], push(i, states, change[i]);
}

} // namespace kp
