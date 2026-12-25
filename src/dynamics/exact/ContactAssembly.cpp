#include <math/StepMemory.h>
#include "ContactAssembly.h"

#include <algorithm>
#include <array>
#include <limits>

namespace kp {
namespace {

constexpr Real kIdle = ContactRows::kIdle;
constexpr Real kSliding = ContactRows::kSliding;

// Остров каждого тела: тела объединяются по парам и связям, неподвижное тело островов не связывает;
// метка острова — наименьший номер его тела.
StepArray<int> islandsOf(const ContactRows& state) {
    StepArray<int> island(state.bodies.size());
    for (size_t i = 0; i < island.size(); ++i) island[i] = int(i);
    const auto root = [&](int body) {
        while (island[size_t(body)] != body) body = island[size_t(body)] = island[island[size_t(body)]];
        return body;
    };
    const auto join = [&](int x, int y) {
        if (state.bodies[x].isStatic() || state.bodies[y].isStatic()) return;
        const int a = root(x);
        const int b = root(y);
        island[size_t(std::max(a, b))] = std::min(a, b);
    };
    for (const ContactRows::Pair& pair : state.pairs) join(pair.a, pair.b);
    for (const Bond& bond : state.bonds) join(bond.a, bond.b);
    for (size_t i = 0; i < island.size(); ++i) island[i] = root(int(i));
    return island;
}

} // namespace

// Порядок неизвестных для разложения: остров за островом, внутри острова пары снизу вверх, у
// пары — её нормали, за ними её трение. Остров — пары, связанные общими подвижными телами;
// неподвижное тело островов не связывает. Между островами в матрице откликов стоят нули, а внутри
// стопки пара связана только с соседними, поэтому в таком порядке матрица блочно-диагональная с
// узкой лентой в каждом блоке — и разложение, которое считает только внутри профиля
// (math/ProfileMatrix.h), тратит время, пропорциональное числу неизвестных, а не его кубу.
StepArray<size_t> ContactAssembly::eliminationOrder(const System& s) const {
    const StepArray<int> island = islandsOf(m_state);
    const auto islandOf = [&](int a, int b) { return island[m_state.bodies[a].isStatic() ? b : a]; };

    // Блоки неизвестных: пары (уже упорядочены снизу вверх), за ними связи в порядке создания.
    // Устойчивая сортировка по острову сохраняет этот порядок внутри острова.
    struct Block {
        int island;
        bool bond;
        size_t index;
    };
    StepArray<Block> blocks;
    for (size_t p = 0; p < m_state.pairs.size(); ++p)
        blocks.push_back({islandOf(m_state.pairs[p].a, m_state.pairs[p].b), false, p});
    for (size_t j = 0; j < m_state.bonds.size(); ++j)
        blocks.push_back({islandOf(m_state.bonds[j].a, m_state.bonds[j].b), true, j});
    std::stable_sort(blocks.begin(), blocks.end(), [](const Block& x, const Block& y) { return x.island < y.island; });

    const size_t n = s.rows.size();
    const size_t firstBond = n + 3 * s.pairs.size();
    StepArray<size_t> order;
    for (const Block& block : blocks) {
        if (block.bond) {
            order.push_back(firstBond + block.index);
            continue;
        }
        const size_t p = block.index;
        for (size_t row = m_state.pairs[p].first; row < m_state.pairs[p].last; ++row)
            if (s.rowPlace[row] < n) order.push_back(s.rowPlace[row]);
        if (s.pairPlace[p] < s.pairs.size())
            for (size_t k = 0; k < 3; ++k) order.push_back(n + 3 * s.pairPlace[p] + k);
    }
    return order;
}

// Система задачи: нормали участвующих строк, трение пар, у которых такие строки есть, связи
// сочленений; места строк и пар в ней, матрица отклика, её диагональ и порядок исключения.
ContactAssembly::System ContactAssembly::assemble(const StepArray<Real>& goal) {
    System s;
    for (size_t i = 0; i < m_state.rows.size(); ++i)
        if (goal[i] != kIdle) {
            s.rows.push_back(i);
            s.lines.push_back(m_state.normalLine(m_state.rows[i]));
        }
    // Начальное предположение: давят точки, где уже есть сила (тёплый старт) или где без неё
    // тела сблизились бы больше допуска. Точка, которой до цели не хватает 10⁻¹² м/с, не давит:
    // у давящей точки скорость обязана сравняться с целью точно, и если тела заперты трением покоя
    // (кубы пирамиды касаются боками и стоят на полу), такому требованию не может ответить никакая
    // сила — решение уходило по этой точке всё дальше с каждым кругом.
    m_state.pressing.assign(m_state.rows.size(), 0);
    for (size_t i : s.rows)
        m_state.pressing[i] = m_state.sum[i] > 0 ||
                              m_state.relativeSpeed(m_state.rows[i], m_state.rows[i].normal) < goal[i] - kSolved;
    addFriction(s, goal);
    addBonds(s);
    s.rowPlace.assign(m_state.rows.size(), s.rows.size());
    for (size_t i = 0; i < s.rows.size(); ++i) s.rowPlace[s.rows[i]] = i;
    s.pairPlace.assign(m_state.pairs.size(), s.pairs.size());
    for (size_t q = 0; q < s.pairs.size(); ++q) s.pairPlace[s.pairs[q]] = q;
    s.matrix = ContactSystem::responseMatrix(m_state.bodies, s.lines);
    for (size_t i = 0; i < s.lines.size(); ++i)
        for (const Entry& entry : s.matrix[i])
            if (entry.column == i) s.diagonal.push_back(entry.value);
    s.order = eliminationOrder(s);
    return s;
}

// Три линии трения на пару с участвующими строками. Не скользит пара, которая покоилась в начале
// отрезка; при ударе — любая, пока трения хватает.
//
// Покоилась — не значит «скольжение ноль». Точки касания вращающихся тел расходятся с ускорением drift, и
// прилипшая пара кончает отрезок со скольжением −h · drift при плечах его начала; к началу следующего
// плечи повернулись, и от него остаётся порядка (h ω / 2) · h · drift. Поворот тела в контакте за отрезок
// не больше kMaxTurn = 0,25 рад, поэтому остаток не больше восьмой доли h · drift. Пара, которая в самом
// деле скользит из-за вращения, скользит быстрее h · drift не меньше чем вчетверо (ω r против h ω² r).
// Граница kCarried = 1/4 — между ними. Без неё пара на вращающейся опоре через шаг считалась скользящей,
// решалась без ухода и теряла a h² / 2 пути: ящик на поворотном столе уходил на 5,5 см за оборот (H112).
void ContactAssembly::addFriction(System& s, const StepArray<Real>& goal) {
    constexpr Real kCarried = Real(0.25);
    m_state.stuck.assign(m_state.pairs.size(), 0);
    for (size_t p = 0; p < m_state.pairs.size(); ++p) {
        const Pair& pair = m_state.pairs[p];
        bool active = false;
        for (size_t i = pair.first; i < pair.last; ++i) active = active || goal[i] != kIdle;
        if (!active || pair.friction == 0) continue;
        s.pairs.push_back(p);
        for (int k = 0; k < 3; ++k) s.lines.push_back(m_state.frictionLine(pair, k));
        const Slip& start = pair.startSlip;
        const Real speed = start[0] * start[0] + start[1] * start[1] + pair.reach * pair.reach * start[2] * start[2];
        const Real drift = pair.drift[0] * pair.drift[0] + pair.drift[1] * pair.drift[1] +
                           pair.reach * pair.reach * pair.drift[2] * pair.drift[2];
        m_state.stuck[p] = !m_state.holding || speed < kSliding * kSliding ||
                           speed < kCarried * kCarried * m_state.holdTime * m_state.holdTime * drift;
    }
}

// Линии связей сочленений. Предел хода, до которого сочленение не дошло, не действует; привод с
// конечной силой за нулевое время импульса не даёт. Сочленение давит на предел, если без его
// силы прошло бы дальше. Пружина с демпфером — линия с податливостью: импульс
// λ = −h (k (e + h v) + c v) даёт конечную скорость v = −γ λ − γ h k e, γ = 1 / (h² k + h c);
// к диагонали добавляется γ, цель — −γ h k e.
void ContactAssembly::addBonds(System& s) {
    for (const Bond& bond : m_state.bonds) s.lines.push_back(ContactRows::bondLine(bond));
    m_state.bondActive.assign(m_state.bonds.size(), 1);
    m_state.bondPressing.assign(m_state.bonds.size(), 0);
    m_state.saturated.assign(m_state.bonds.size(), 0);
    m_state.bondFlips.assign(m_state.bonds.size(), 0);
    s.soft.assign(s.lines.size(), 0);
    for (size_t j = 0; j < m_state.bonds.size(); ++j)
        if (m_state.bonds[j].soft && m_state.holdTime > 0)
            s.soft[s.lines.size() - m_state.bonds.size() + j] = 1 / (m_state.holdTime * m_state.holdTime *
                                                                         m_state.bonds[j].stiffness +
                                                                     m_state.holdTime * m_state.bonds[j].damping);
    for (size_t j = 0; j < m_state.bonds.size(); ++j) {
        // За нулевое время пружина и демпфер импульса не дают.
        m_state.bondActive[j] = !m_state.bonds[j].idle && m_state.driveCap(j) > 0 &&
                                !(m_state.bonds[j].soft && m_state.holdTime == 0);
        m_state.bondPressing[j] = m_state.bonds[j].oneSided &&
                                  m_state.speed(ContactRows::bondLine(m_state.bonds[j])) < m_state.bondGoal[j];
    }
}

} // namespace kp
