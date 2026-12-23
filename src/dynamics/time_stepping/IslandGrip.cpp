#include <dynamics/time_stepping/IslandGrip.h>

#include <dynamics/event_driven/ActiveSet.h>

#include <algorithm>

namespace kp {

namespace {

constexpr int kRounds = 16;           // перемен «стоит — скользит» на одно решение, не больше
constexpr int kTurns = 2;             // столько раз площадка возвращается от скольжения к покою, не больше: иначе перебор ходит по кругу
constexpr Real kLimit = Real(1e-6);   // доля предела: выход за него меньше — округление
constexpr Real kLoose = Real(1e-2);   // доля предела: опора, ослабшая меньше, решения не меняет
constexpr Real kSlides = Real(1e-5);  // м/с: стоящая площадка скользит быстрее — решать; при 1e-3 тонну уводит на 2,7 мм, при 1e-5 — на 0,01

} // namespace

// Предел трения площадки при нормальных импульсах force: μ Σ λ и μ Σ λ r.
IslandGrip::Bound IslandGrip::carry(size_t p, const StepArray<Real>& force) const {
    const Patch& patch = m_patches[p];
    Bound bound;
    for (size_t i = patch.begin; i < patch.end; ++i) bound.force += force[i], bound.moment += m_presses[i].lever * force[i];
    bound.force *= patch.coefficient, bound.moment *= patch.coefficient;
    return bound;
}

bool IslandGrip::slides() const {
    return std::any_of(m_patches.begin(), m_patches.end(), [&](const Patch& patch) {
        Real load = 0, lever = 0;
        for (size_t i = patch.begin; i < patch.end; ++i) load += m_presses[i].impulse, lever += m_presses[i].lever * m_presses[i].impulse;
        const auto escapes = [&](Real held, Real most, Real speed) { return held < Real(0.999) * patch.coefficient * most && speed > kSlides; };
        return load > 0 && (escapes(patch.rub.length(), load, patch.slip.length()) || escapes(abs(patch.twist), lever, abs(patch.spin) * lever / load));
    });
}

void IslandGrip::build(Span<Body> bodies) {
    for (const Press& press : m_presses) {
        m_system.rows.push_back(m_system.lines.size()), m_system.lines.push_back(press.line);
        m_before.push_back(press.impulse), m_free.push_back(press.excess), m_pressing.push_back(press.impulse > 0);
    }
    for (size_t p = 0; p < m_patches.size(); ++p) {
        const Patch& patch = m_patches[p];
        const CentreFriction::Frame& at = patch.at;
        const int a = m_presses[patch.begin].line.a, b = m_presses[patch.begin].line.b;
        m_bounds.push_back(carry(p, m_before));
        for (const Vector3& along : {at.tangent1, at.tangent2}) m_system.lines.push_back({a, b, along, at.centreA.cross(along), at.centreB.cross(along)});
        m_system.lines.push_back({a, b, {}, at.normal, at.normal});
    }
    for (const Patch& patch : m_patches)
        for (const auto& [force, speed] : {std::pair(patch.rub.x, patch.slip.x), std::pair(patch.rub.y, patch.slip.y), std::pair(patch.twist, patch.spin)})
            m_before.push_back(force), m_free.push_back(speed);
    // Неизвестные — полные импульсы: из скорости вычитается вклад уже приложенных, с добавкой kProximal, как у нормалей островка.
    const size_t total = m_system.lines.size();
    m_system.matrix = ContactSystem::responseMatrix(bodies, m_system.lines);
    m_system.diagonal.assign(total, 0), m_system.soft.assign(total, 0), m_unknown.assign(total, 1), m_force = m_before;
    for (size_t i = 0; i < total; ++i) {
        m_system.order.push_back(i);
        for (const ContactSystem::Entry& entry : m_system.matrix[i]) {
            if (entry.column == i) m_system.diagonal[i] = entry.value;
            m_free[i] -= entry.value * m_before[entry.column];
        }
        m_free[i] -= kProximal * m_system.diagonal[i] * m_before[i];
    }
}

// Скорость вдоль линии при силах m_force.
Real IslandGrip::speedOf(size_t line) const {
    Real speed = m_free[line] + kProximal * m_system.diagonal[line] * m_before[line];
    for (const ContactSystem::Entry& entry : m_system.matrix[line]) speed += entry.value * m_force[entry.column];
    return speed;
}

// Нормали и стоящие площадки при заданных силах скользящих.
void IslandGrip::solveHeld(Span<Body> bodies, int iterations) {
    StepArray<Real> free = m_free, start = m_force, force(m_force.size());
    for (size_t i = 0; i < free.size(); ++i)
        for (const ContactSystem::Entry& entry : m_system.matrix[i])
            if (!m_unknown[entry.column]) free[i] += entry.value * m_force[entry.column];
    for (size_t i = 0; i < start.size(); ++i)
        if (!m_unknown[i]) start[i] = 0;
    const std::vector<Bond> noBonds;
    StepArray<char> noBondSet;
    ActiveSet set(bodies, m_system, noBonds, m_pressing, noBondSet);
    set.iterations = iterations, set.start = &start;
    set.solve(m_unknown, free, force);
    m_spent += set.spent();
    for (size_t i = 0; i < force.size(); ++i)
        if (m_unknown[i]) m_force[i] = i < m_presses.size() ? std::max(Real(0), force[i]) : force[i];
}

// Линии [first, last) — сила в касательной плоскости или момент. За пределом most площадка скользит, и сила стоит на пределе; если
// такая сила тянет по ходу движения, на деле площадка стоит. true — линии на своём месте.
bool IslandGrip::cross(Bound& bound, size_t first, size_t last, Real most) {
    Real size = 0, power = 0;
    for (size_t i = first; i < last; ++i) size += m_force[i] * m_force[i], power += m_force[i] * speedOf(i);
    size = sqrt(size);
    if (m_unknown[first] ? size <= most * (1 + kLimit) : power <= 0 || bound.turns >= kTurns) return true;
    const bool stands = !m_unknown[first];
    for (size_t i = first; i < last; ++i) {
        m_unknown[i] = stands;
        if (!stands) m_force[i] *= most / size;
    }
    bound.turns += stands;
    return false;
}

bool IslandGrip::regroup(size_t p) {
    const size_t t = frictionOf(p);
    const bool settled = cross(m_bounds[p], t, t + 2, m_bounds[p].force);
    return cross(m_bounds[p], t + 2, t + 3, m_bounds[p].moment) && settled;
}

// Опора площадки ослабла — ослаб и предел. true — пределы прежние.
bool IslandGrip::lower(size_t p) {
    const Bound now = carry(p, m_force);
    Bound& bound = m_bounds[p];
    if (now.force >= bound.force * (1 - kLoose) && now.moment >= bound.moment * (1 - kLoose)) return true;
    bound.force = std::min(bound.force, now.force), bound.moment = std::min(bound.moment, now.moment);
    for (size_t i = frictionOf(p); i < frictionOf(p) + 3; ++i) m_unknown[i] = 1; // скользящие ищутся заново: предел у них другой
    return false;
}

// Круги могли кончиться раньше, чем все площадки вошли в пределы.
void IslandGrip::clamp(size_t p) {
    const size_t t = frictionOf(p);
    const Bound& bound = m_bounds[p];
    const Real rubbed = rub(p).length(), share = rubbed > bound.force ? bound.force / rubbed : Real(1);
    m_force[t] *= share, m_force[t + 1] *= share, m_force[t + 2] = std::max(-bound.moment, std::min(bound.moment, m_force[t + 2]));
}

void IslandGrip::solve(Span<Body> bodies, int iterations) {
    build(bodies);
    for (int round = 0; round < kRounds; ++round) {
        solveHeld(bodies, iterations > 0 ? std::max(1, iterations - m_spent) : 0);
        bool settled = true;
        for (size_t p = 0; p < m_patches.size(); ++p) settled &= regroup(p);
        if (settled)
            for (size_t p = 0; p < m_patches.size(); ++p) settled &= lower(p);
        if (settled || (iterations > 0 && m_spent >= iterations)) break;
    }
    for (size_t p = 0; p < m_patches.size(); ++p) clamp(p);
}

} // namespace kp
