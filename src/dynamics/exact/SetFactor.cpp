#include "SetFactor.hpp"

#include <algorithm>

namespace kp {

// Правка на линию стоит порядка stored() действий, разложение с нуля — во много раз больше, поэтому
// заново оно собирается редко. Линии, добавленные правками, идут в конец разложения и профиль расширяют:
// когда L хранит вдвое больше, чем после сборки, каждая правка вдвое дороже, и разложение собирается
// заново — теми же добавлениями строк, в порядке system.order, где профиль узкий. Замер на рывке куба
// пирамиды: сборка после каждых «ширина строки» правок давала кадр до 21 мс, без неё — до 14 мс.
void SetFactor::follow(const ContactSystem& system, const StepArray<char>& member) {
    const bool rebuilt = m_factor.stored() > 2 * m_fresh;
    if (rebuilt) {
        m_factor.clear();
        m_lines.clear();
        std::fill(m_place.begin(), m_place.end(), m_place.size());
    }
    compare(system, member);
    for (size_t place : m_leaving) remove(place);
    for (size_t line : m_entering) append(system, line);
    if (rebuilt || m_fresh == 0) m_fresh = m_factor.stored();
}

// Выходящие — с конца разложения: хвост, который правит удаление, короче, и места остальных выходящих
// от удаления не сдвигаются.
void SetFactor::compare(const ContactSystem& system, const StepArray<char>& member) {
    m_leaving.clear();
    m_entering.clear();
    for (size_t p = m_lines.size(); p-- > 0;)
        if (!member[m_lines[p]]) m_leaving.push_back(p);
    for (size_t line : system.order)
        if (member[line] && m_place[line] == m_place.size()) m_entering.push_back(line);
}

// Профиль строки — от самой ранней связанной с ней линии набора. Диагональ — как в ActiveSet::solveOn:
// с добавкой kProximal и податливостью линии.
void SetFactor::append(const ContactSystem& system, size_t line) {
    size_t first = m_lines.size();
    for (const ContactSystem::Entry& entry : system.matrix[line]) first = std::min(first, m_place[entry.column]);
    m_work.assign(m_lines.size() - first, 0);
    Real diagonal = 0;
    for (const ContactSystem::Entry& entry : system.matrix[line]) {
        if (entry.column == line)
            diagonal = entry.value * (1 + kProximal) + system.soft[line];
        else if (m_place[entry.column] < m_lines.size())
            m_work[m_place[entry.column] - first] = entry.value;
    }
    m_factor.append(int(first), m_work, diagonal);
    m_place[line] = m_lines.size();
    m_lines.push_back(line);
}

void SetFactor::remove(size_t place) {
    m_factor.remove(int(place));
    m_place[m_lines[place]] = m_place.size();
    m_lines.erase(m_lines.begin() + std::ptrdiff_t(place));
    for (size_t p = place; p < m_lines.size(); ++p) m_place[m_lines[p]] = p;
}

void SetFactor::solve(const StepArray<Real>& free, StepArray<Real>& force) {
    m_work.resize(m_lines.size());
    for (size_t p = 0; p < m_lines.size(); ++p) m_work[p] = -free[m_lines[p]];
    m_factor.solve(m_work);
    std::fill(force.begin(), force.end(), Real(0));
    for (size_t p = 0; p < m_lines.size(); ++p) force[m_lines[p]] = m_work[p];
}

} // namespace kp
