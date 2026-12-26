#include "ActiveSet.hpp"

#include "BodySpaceSolve.hpp"
#include "SetFactor.hpp"
#include "math/ProfileMatrix.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>
#include <optional>

namespace kp {

constexpr Real kVanished = Real(1e-6); // доля допуска решения: меньшая сила в точке — ноль

// Решает, какие односторонние линии давят, а какие нет, и находит их импульсы.
//
// Односторонние линии — нормали точек контакта и пределы хода сочленений: они толкают, но не тянут. Линии трения и
// запертых свобод участвуют всегда: это равенства, и знак их импульса не ограничен.
//
// Быстрый путь (permute). Предположение проверяется решением системы. Нарушения — отрицательная сила в давящей точке
// или сближение в недавящей — исправляются все разом, пока их число убывает (Júdice, Pires). Обычно хватает нескольких
// решений.
//
// Надёжный путь (descend) — когда число нарушений убывать перестало. Так бывает, когда у точки и сила, и скорость
// нулевые: в пирамиде кубов сотни точек касаются без нагрузки, и перестановки блуждают. Та же задача — это наименьшее
// значение выпуклой функции ½ λᵀ A λ + bᵀ λ при λ >= 0, и по ней можно спускаться:
//   1. в набор входит точка с наибольшим сближением;
//   2. если на новом наборе чья-то сила стала отрицательной, шаг укорачивается до первой обнулившейся силы, и эта
//      точка из набора выходит.
// Функция убывает на каждом шаге, поэтому наборы не повторяются и перебор конечен. Lawson, Hanson, «Solving Least
// Squares Problems», 1974, глава 23.
void ActiveSet::solve(const StepArray<char>& unknown, const StepArray<Real>& free, StepArray<Real>& force) {
    m_unknown = &unknown;
    m_free = &free;
    m_sided.clear();
    m_sided.reserve(m_system.lines.size());
    for (size_t i = 0; i < m_system.lines.size(); ++i)
        if (unknown[i] && oneSided(i)) m_sided.push_back(i);
    m_margin.assign(m_system.lines.size(), 0);
    m_spent = 0;
    if (start || !permute(force)) descend(force);
}

bool ActiveSet::oneSided(size_t i) const {
    const size_t n = m_system.rows.size();
    const size_t firstBond = m_system.lines.size() - m_bonds.size();
    return i < n || (i >= firstBond && m_bonds[i - firstBond].oneSided);
}

char& ActiveSet::pressing(size_t i) {
    const size_t n = m_system.rows.size();
    const size_t firstBond = m_system.lines.size() - m_bonds.size();
    return i < n ? m_pressing[m_system.rows[i]] : m_bondPressing[i - firstBond];
}

// Решение системы на нынешнем наборе: силы участвующих линий — в force, запас скорости недавящих
// односторонних — в m_margin. Сначала разложение в осях тел (BodySpaceSolve); если оно дороже
// профиля — Холецкий по профилю.
void ActiveSet::solveOn(StepArray<Real>& force) {
    ++m_spent;
    const StepMemory::Scope scope; // force и m_margin созданы раньше и здесь не растут
    const StepArray<char>& unknown = *m_unknown;
    const size_t total = m_system.lines.size();
    StepArray<size_t> active;
    for (size_t i : m_system.order)
        if (unknown[i] && (!oneSided(i) || pressing(i))) active.push_back(i);
    const size_t m = active.size();
    StepArray<size_t> position(total, m); // место линии среди участвующих; m — не участвует
    for (size_t p = 0; p < m; ++p) position[active[p]] = p;
    StepArray<size_t> leftmost(m);
    Real cost = 0; // цена разложения: сумма квадратов ширины профиля
    for (size_t p = 0; p < m; ++p) {
        leftmost[p] = p;
        for (const ContactSystem::Entry& entry : m_system.matrix[active[p]])
            leftmost[p] = std::min(leftmost[p], position[entry.column]);
        cost += Real(p - leftmost[p] + 1) * Real(p - leftmost[p] + 1);
    }
    StepArray<Real> x(m);
    for (size_t p = 0; p < m; ++p) x[p] = -(*m_free)[active[p]];
    if (!BodySpaceSolve(m_bodies, m_system).solve(active, cost, x)) {
        ProfileMatrix a;
        for (size_t p = 0; p < m; ++p) {
            a.addRow(int(leftmost[p]));
            for (const ContactSystem::Entry& entry : m_system.matrix[active[p]])
                if (position[entry.column] <= p) a.at(int(p), int(position[entry.column])) = entry.value;
            a.at(int(p), int(p)) *= 1 + kProximal;
            a.at(int(p), int(p)) += m_system.soft[active[p]]; // у жёсткой линии ноль: биты прежние
        }
        solveCholesky(a, x);
    }
    std::fill(force.begin(), force.end(), Real(0));
    for (size_t p = 0; p < m; ++p) force[active[p]] = x[p];
    measure(force);
}

// Запас скорости недавящих односторонних линий при силах force (у линий вне набора они нулевые).
void ActiveSet::measure(const StepArray<Real>& force) {
    for (size_t i : m_sided) {
        if (pressing(i)) continue;
        m_margin[i] = (*m_free)[i];
        for (const ContactSystem::Entry& entry : m_system.matrix[i]) m_margin[i] += entry.value * force[entry.column];
    }
}

// То же решение на нынешнем наборе, но разложением, идущим за набором (SetFactor): в спуске набор между
// соседними решениями отличается на одну-две линии, и правка стоит m² действий, а не разложения заново.
void ActiveSet::solveKept(SetFactor& factor, StepArray<char>& member, StepArray<Real>& force) {
    ++m_spent;
    for (size_t i = 0; i < member.size(); ++i) member[i] = (*m_unknown)[i] && (!oneSided(i) || pressing(i));
    factor.follow(m_system, member);
    factor.solve(*m_free, force);
    measure(force);
}

// Быстрый путь: все нарушения переставляются разом, пока их число убывает (не дольше десяти
// решений без убыли). true — набор найден.
bool ActiveSet::permute(StepArray<Real>& force) {
    int fewest = int(m_sided.size()) + 1;
    int patience = 10;
    for (;;) {
        const StepMemory::Scope scope;
        solveOn(force);
        StepArray<size_t> violated;
        for (size_t i : m_sided) {
            // Допуск на силу — тот же допуск на скорость, переведённый в импульс: иначе точка с
            // силой −10⁻¹⁵ считалась бы нарушением, а после перестановки нарушением считалось бы
            // её сближение, и она переставлялась бы туда и обратно.
            if (pressing(i) ? force[i] < -kSolved / m_system.diagonal[i] : m_margin[i] < -kSolved)
                violated.push_back(i);
        }
        if (violated.empty()) return true;
        if (int(violated.size()) < fewest) {
            fewest = int(violated.size());
            patience = 10;
        } else if (patience-- == 0)
            return false;
        for (size_t i : violated) pressing(i) = !pressing(i);
    }
}

// Точка, с которой начинается спуск: ноль или заданная допустимая точка start; набор — её давящие линии
// (набор, на котором остановились перестановки, к ней отношения не имеет).
StepArray<Real> ActiveSet::descentStart() {
    StepArray<Real> held(m_system.lines.size(), 0);
    if (!start) return held;
    held = *start;
    for (size_t i : m_sided) pressing(i) = held[i] > 0;
    return held;
}

// Надёжный путь — спуск. held — нынешняя допустимая точка: силы односторонних линий в ней
// неотрицательны. Без start он начинается с набора, на котором остановились перестановки: первый же шаг
// от нуля выбрасывает из набора все точки с отрицательной силой.
void ActiveSet::descend(StepArray<Real>& force) {
    StepArray<Real> held = descentStart();
    StepArray<char> member(m_system.lines.size());
    std::optional<SetFactor> own;
    if (!kept) own.emplace(m_system.lines.size());
    SetFactor& factor = kept ? *kept : *own;
    Entering entering{{}, StepArray<char>(m_system.lines.size(), 0), true};
    entering.lines.reserve(m_sided.size());
    for (size_t round = 0; round < 3 * m_sided.size() + 50; ++round) {
        if (!settle(factor, member, held, force)) return void(force = held); // предел работы: допустимая точка
        held = force;
        if (!admit(entering)) break;
    }
}

// Шаг от held к решению на нынешнем наборе. Если оно делает чью-то силу отрицательной, шаг укорачивается
// до первой обнулившейся силы, эта точка из набора выходит, и решение повторяется. false — предел работы
// исчерпан; held при этом допустима.
bool ActiveSet::settle(SetFactor& factor, StepArray<char>& member, StepArray<Real>& held, StepArray<Real>& force) {
    for (;;) {
        if (iterations > 0 && m_spent >= iterations) return false;
        solveKept(factor, member, force);
        Real step = 1;
        bool blocked = false;
        for (size_t i : m_sided) {
            if (!pressing(i) || force[i] > 0) continue;
            blocked = true;
            step = std::min(step, held[i] > 0 ? held[i] / (held[i] - force[i]) : Real(0));
        }
        if (!blocked) return true;
        for (size_t i = 0; i < held.size(); ++i)
            if ((*m_unknown)[i]) held[i] += step * (force[i] - held[i]);
        for (size_t i : m_sided)
            if (pressing(i) && force[i] <= 0 && held[i] <= kSolved / m_system.diagonal[i] * kVanished) {
                pressing(i) = 0;
                held[i] = 0;
            }
    }
}

// В набор входят все нарушенные точки разом: на холодном старте и при обвале кучи их десятки, и по одной
// предел работы кончался бы раньше набора. Шаг к решению на расширенном наборе функцию не увеличивает —
// прежняя точка лежит в том же подпространстве, — но вошедшие разом могут все получить отрицательную силу
// и выйти, не сдвинув точку. Тогда следующий круг вводит одну, самую нарушенную: её сила на новом наборе
// положительна (Lawson, Hanson), и функция убывает строго. Точка, не вошедшая и одна, откладывается до
// первого удачного входа. false — нарушенных нет: набор найден.
bool ActiveSet::admit(Entering& entering) {
    const bool stayed = std::any_of(entering.lines.begin(), entering.lines.end(),
                                    [&](size_t i) { return pressing(i) != 0; });
    if (stayed)
        std::fill(entering.refused.begin(), entering.refused.end(), 0);
    else if (entering.lines.size() == 1)
        entering.refused[entering.lines[0]] = 1;
    entering.together = stayed || entering.lines.empty() || (entering.together && entering.lines.size() == 1);
    entering.lines.clear();
    size_t worst = m_system.lines.size();
    Real most = -kSolved;
    for (size_t i : m_sided) {
        if (pressing(i) || entering.refused[i] || !(m_margin[i] < -kSolved)) continue;
        if (entering.together) entering.lines.push_back(i);
        if (m_margin[i] < most) {
            most = m_margin[i];
            worst = i;
        }
    }
    if (worst == m_system.lines.size()) return false;
    if (!entering.together) entering.lines.push_back(worst);
    for (size_t i : entering.lines) pressing(i) = 1;
    return true;
}

} // namespace kp
