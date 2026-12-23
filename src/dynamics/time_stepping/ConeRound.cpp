#include "ConeMath.h"
#include <dynamics/time_stepping/ConeRound.h>

#include <algorithm>
#include <limits>

namespace kp {

namespace {

constexpr Real kSolved = Real(1e-2), kEased = Real(0.3); // доли нарушения, с которого круг начался: круг решён — и круг покоя. Круги сходятся
                                                          // при любой доле меньше единицы (Solodov, Svaiter 1999)
constexpr Real kFloor = Real(1e-5);  // доля скорости острова: точнее круг не решается
constexpr Real kReuse = Real(0.25);  // прежнее разложение годится, пока остаток убывает хотя бы во столько раз
constexpr Real kFlat = Real(0.1);    // доля начального наклона: шаг вдоль направления Ньютона найден
constexpr int kStalled = 3;          // прыжков подряд без нового наименьшего расхождения: круг не сойдётся
constexpr int kLeaps = 8;            // прямо-двойственных шагов, не больше

} // namespace

void ConeRound::require(Real wrong, Real scale, bool quiet) {
    m_wrong = wrong, m_enough = std::max((quiet ? kEased : kSolved) * wrong, kFloor * scale), m_sure = quiet;
}

void ConeRound::restart() {
    m_system.velocity = m_start;
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.along = speed(m_system.patches[i], m_system.velocity.data()) + c.aim, c.held = c.start;
        worst = larger(worst, look(c, m_system.patches[i].friction, m_system.softness, false));
    }
    m_wrong = sqrt(largest(worst));
}

// Импульсы точек по их скоростям, силы — телам: антиградиент Jᵀ (λ − λ₀) − M (v − v₀) и остаток круга.
void ConeRound::collect() {
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.pull = c.start - c.stiffness * c.along, settlePull(c, m_system.patches[i].friction, c.held);
    }
    m_left = gather();
}

Real ConeRound::gather() {
    m_force.assign(m_system.velocity.size(), Twist{}), m_against.resize(m_system.velocity.size());
    for (size_t i = 0; i < m_system.patches.size(); ++i) push(m_system.patches[i], m_system.points[i].held - m_system.points[i].start, m_force.data());
    Real left = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const ConeBody& body = m_system.bodies[b];
        m_against[b] = m_force[b] - momentum(body, m_system.velocity[b] - m_start[b]);
        left = std::max(left, dot(m_against[b], response(body, m_against[b])) / body.mass);
    }
    return sqrt(left);
}

// Что делает точка, решает y = λ − r (u + (λ − λ₀) / ρ), а не λ₀ − ρ u: жёсткость ρ не раздувает малую скорость до смены состояния. r — масса
// точки; прыжок не приблизил — масса тела делится между всеми его точками (mass splitting, Tonge и др. 2012): вместе их ответы тело не
// перебрасывают, и трение восьми точек лёгкого кубика не гоняет его туда-сюда.
// Равновесие M (v − v₀) = Jᵀ (λ − λ₀) держится точно.
bool ConeRound::leap(int most, bool held) {
    const Real first = held ? resume() : m_wrong;
    Real last = first, least = std::numeric_limits<Real>::infinity();
    int stalled = 0; // прыжков подряд без нового наименьшего расхождения
    for (int k = 0;; ++k) {
        if (k) last = advance(stalled > 0), stalled = last < least ? 0 : stalled + 1, least = std::min(least, last);
        if (last <= m_enough && (k || !m_sure)) {
            for (ConePoints& c : m_system.points) c.held = c.trial;
            return m_left = last, true;
        }
        if (k == std::min(most, kLeaps) || stalled >= kStalled) break;
        step(), ++steps;
    }
    return m_apart = last > first, m_system.kept = false;
}

bool ConeRound::nearer(Real wrong) const {
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePoints& c = m_system.points[i];
        const Lanes3 off = nearest(c, c.found - c.mass * c.pace, m_system.patches[i].friction) - c.found;
        worst = larger(worst, dot(off, off) * c.inverse * c.inverse);
    }
    return sqrt(largest(worst)) < wrong;
}

// Начало — готовое решение соседней задачи: импульсы found и скорости step уравновешены. Опора скользящих точек — тоже оттуда: оно знает вес
// груза сверху. Но у заклиненных тел точки распирают друг друга как угодно сильно, поэтому она не больше импульса, который остановил бы
// остров целиком.
Real ConeRound::resume() {
    Real whole = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) whole += m_system.bodies[b].mass * sqrt(sum(m_start[b].linear * m_start[b].linear) + m_system.bodies[b].radius * m_system.bodies[b].radius * sum(m_start[b].angular * m_start[b].angular));
    m_system.velocity = m_system.step;
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const Lanes& friction = m_system.patches[i].friction;
        ConePoints& c = m_system.points[i];
        c.held = c.found, c.along = c.pace, c.limit = larger(c.limit, friction * smaller(c.held.x, all(whole)));
        worst = larger(worst, look(c, friction, m_system.softness, false));
    }
    return sqrt(largest(worst));
}

// Импульсы и скорости точек после шага тел step — и чего точки хотят теперь; ответ — наибольшее расхождение того и другого, м/с.
Real ConeRound::advance(bool shared) {
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes3 change = speed(p, m_system.step.data());
        Lanes3 kept = c.built * change;
        if (c.act == ConePoints::Act::slides) kept = kept + bent(m_system.slopes[i], change);
        c.held = c.held + c.trial - c.stiffness * kept, c.along = c.along + change;
        worst = larger(worst, look(c, p.friction, m_system.softness, shared));
    }
    return sqrt(largest(worst));
}

// (M + Jᵀ ρ P J) Δv = Jᵀ (λ + S e − λ₀) − M (v − v₀): e — расхождение точек, P — производная проекции, S = I + (1/ε − 1) P. Без S e справа —
// остаток равновесия: ошибку прошлого решения, которую жёсткость 1/ε раздувает, исправляет следующее. В trial остаётся S e.
void ConeRound::step() {
    const Real softness = m_system.softness;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.step[b] = momentum(m_system.bodies[b], m_start[b] - m_system.velocity[b]);
    m_system.begin();
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        m_system.add(i, softness);
        const Lanes3 left = c.trial - c.held;
        Lanes3 kept = c.built * left;
        if (c.act == ConePoints::Act::slides) kept = kept + bent(m_system.slopes[i], left);
        c.trial = left + (1 / (softness * c.own) - 1) * kept;
        const Lanes3 whole = c.held - c.start + c.trial;
        if (any((whole.x != Lanes{}) | (whole.y != Lanes{}) | (whole.z != Lanes{}))) push(p, whole, m_system.step.data());
    }
    m_system.factor();
    m_system.solve();
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = m_system.velocity[b] + m_system.step[b];
}

// Производная цели вдоль шага в его доле part: растёт, потому что цель выпукла. Силы точек там — в trial.
Real ConeRound::slope(Real part) {
    Lanes total{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.trial = nearest(c, c.pull - all(part) * c.along, m_system.patches[i].friction);
        total += dot(c.trial - c.start, c.along) / pick(c.stiffness > Lanes{}, c.stiffness, all(1));
    }
    return m_linear + part * m_square - sum(total);
}

// Доля шага, где производная обращается в ноль: полный шаг у решения, иначе — деление отрезка по секущей.
Real ConeRound::search(Real first, Real whole) {
    if (whole <= -kFlat * first) return 1;
    Real low = 0, high = 1, atLow = first, atHigh = whole;
    for (int k = 0; k < 40; ++k) {
        Real part = (low * atHigh - high * atLow) / (atHigh - atLow);
        if (k % 3 == 2) part = (low + high) / 2;
        const Real at = slope(part);
        if (abs(at) <= -kFlat * first) return part;
        (at < 0 ? low : high) = part, (at < 0 ? atLow : atHigh) = at;
    }
    slope(low);
    return low;
}

void ConeRound::descend(int most) {
    if (m_apart) restart(); // разлетелся — от начала круга
    collect();
    for (; most > 0 && m_left > m_enough; --most) lower(), ++steps;
}

void ConeRound::lower() {
    if (!m_system.kept) {
        m_system.begin();
        for (size_t i = 0; i < m_system.patches.size(); ++i) m_system.add(i, 1);
        m_system.factor();
    }
    m_system.step = m_against, m_system.solve();
    Real down = 0;
    m_linear = m_square = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const Twist &change = m_system.step[b], p = momentum(m_system.bodies[b], change);
        down -= dot(change, m_against[b]);
        m_linear += dot(p, m_system.velocity[b] - m_start[b]), m_square += dot(p, change);
    }
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.along = c.stiffness * speed(m_system.patches[i], m_system.step.data());
    }
    const Real part = search(down, slope(1)), before = m_left;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.pull = c.pull - all(part) * c.along, settlePull(c, m_system.patches[i].friction, c.held);
    }
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = m_system.velocity[b] + all(part) * m_system.step[b];
    m_left = gather();
    if (m_left > kReuse * before) m_system.kept = false;
}

// Оборванный круг берётся долей: до неё двойственная цель ½ |Jᵀ Δλ|²_M⁻¹ + Δλ · (J v₀ + b) убывает, а λ остаётся в конусе, поэтому
// энергии он не добавит.
Real ConeRound::portion() const {
    Lanes down{}, square{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePoints& c = m_system.points[i];
        const Lanes3 change = c.held - c.start;
        down -= dot(change, speed(m_system.patches[i], m_start.data()) + c.aim), square += dot(change, change) / pick(c.stiffness > Lanes{}, c.stiffness, all(1));
    }
    Real whole = sum(square);
    for (size_t b = 0; b < m_system.bodies.size(); ++b) whole += dot(m_force[b], response(m_system.bodies[b], m_force[b]));
    return whole > sum(down) ? std::max(Real(0), sum(down) / whole) : 1;
}

// v = v₀ + M⁻¹ Jᵀ (λ − λ₀): общий импульс не теряется. Предел скользящей точки взят до круга; держит она или нет, решает опора, которая
// вышла.
bool ConeRound::settle(Real share) {
    const Real part = m_left > m_enough ? portion() : 1;
    m_force.assign(m_system.velocity.size(), Twist{});
    bool calm = true, same = m_system.pure;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes3 change = c.held - c.start;
        push(p, change, m_force.data()), p.impulse = all(1 / share) * (c.start + all(part) * change);
        const Lanes zero{}, limit = p.friction * pick(c.lift > zero, c.pull.x, c.held.x), tangent = c.pull.y * c.pull.y + c.pull.z * c.pull.z;
        const Lanes bound = limit + m_enough * c.mass;
        const LaneMask holds = (c.pull.x > zero) & (tangent <= bound * bound), open = c.held.x <= zero;
        c.grip = pick(holds, all(1), zero), calm = calm && !any(~(holds | open)), same = same && !any(c.grip != c.built);
    }
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = m_start[b] + all(part) * response(m_system.bodies[b], m_force[b]);
    m_system.fits = m_system.kept && same;
    return calm;
}

} // namespace kp
