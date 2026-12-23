#include "ConeMath.h"
#include <dynamics/time_stepping/ConeLone.h>

#include <algorithm>

namespace kp {

namespace {

using Twist = ConeLone::Twist;

// m/ρ в матрице шага. Ответ от неё не зависит — только путь к нему: у жёсткой мало шагов, но с далёкого начала точки меняют своё дело по
// кругу. Не сошлось за kSwings — матрица мягкая и твердеет заново.
constexpr Real kGive = Real(5e-4), kLoose = Real(0.1), kHarden = Real(0.1);
constexpr int kSwings = 4, kSteps = 12;
constexpr Real kFine = Real(1e-2); // доля точности: грубее — ещё один шаг, иначе покой полз бы с её скоростью

inline Lanes next(Lanes a) { return Lanes{a[1], a[2], a[0], a[3]}; } // (y, z, x)
inline Lanes acrossOf(Lanes a, Lanes b) { return next(a * next(b) - next(a) * b); } // a × b; четвёртое число — ноль

} // namespace

// A Δv + B Δω = f, C Δv + D Δω = t: в четвёртых числах строк B и D — правые части. Определители здесь не страшны: жёсткости тела разнятся в
// тысячи раз, а не в миллиарды.
struct ConeLone::Equations {
    Lanes a[3]{}, b[3]{}, c[3]{}, d[3]{};

    Twist solve() const {
        const Lanes across[3] = {acrossOf(a[1], a[2]), acrossOf(a[2], a[0]), acrossOf(a[0], a[1])}; // столбцы A⁻¹ det A
        const Lanes scale = all(1 / sum(a[0] * across[0]));
        Lanes x[3], left[3]; // A⁻¹ (B | f) и D − C A⁻¹ B | t − C A⁻¹ f
        for (int i = 0; i < 3; ++i) x[i] = scale * (all(across[0][i]) * b[0] + all(across[1][i]) * b[1] + all(across[2][i]) * b[2]);
        for (int k = 0; k < 3; ++k) left[k] = d[k] - (all(c[k][0]) * x[0] + all(c[k][1]) * x[1] + all(c[k][2]) * x[2]);
        const Lanes turned[3] = {acrossOf(left[1], left[2]), acrossOf(left[2], left[0]), acrossOf(left[0], left[1])};
        constexpr Lanes three{1, 1, 1, 0}, right{0, 0, 0, 1};
        Twist answer;
        answer.angular = all(1 / sum(left[0] * turned[0])) * (all(left[0][3]) * turned[0] + all(left[1][3]) * turned[1] + all(left[2][3]) * turned[2]);
        const Lanes along = right - three * answer.angular;
        answer.linear = sums({x[0] * along, x[1] * along, x[2] * along});
        return answer;
    }
};

// Ответ закона на y = λ − m u; возвращается квадрат расхождения, м²/с².
Lanes ConeLone::look(size_t patch) {
    const Lanes& friction = m_system.patches[patch].friction;
    ConePoints& c = m_system.points[patch];
    Reply& reply = m_replies[patch];
    const Lanes3 y = c.held - c.mass * c.along;
    const Lanes zero{}, one = all(1), square = y.y * y.y + y.z * y.z, most = friction * y.x;
    const LaneMask inside = (y.x > zero) & (square <= most * most), moves = c.slides > zero;
    const LaneMask surface = ~inside & ((y.x > zero) | (~moves & (friction * friction * square > y.x * y.x)));
    c.pull = y, c.holds = pick(inside, one, zero), reply.slides = any(surface);
    Lanes3 to = pick(inside, y, Lanes3{});
    if (reply.slides) {
        const Lanes tangent = root(square), inverse = one / pick(tangent > zero, tangent, one);
        reply.c = inverse * y.y, reply.s = inverse * y.z, reply.right = pick(moves, zero, friction);
        const Lanes along = pick(surface, one / (one + reply.right * friction), zero), normal = along * (y.x + reply.right * tangent), rub = friction * normal;
        reply.along = along, reply.across = rub * inverse;
        to = to + Lanes3{normal, rub * reply.c, rub * reply.s};
    }
    reply.wish = to - c.held;
    return dot(reply.wish, reply.wish) * c.inverse * c.inverse;
}

// Δλ = S e − K Δu: K — m / give у держащей точки, S e — в wish. Телу достаются Jᵀ K J и Jᵀ (λ − λ₀ + S e).
void ConeLone::add(size_t patch, Equations& to) {
    const ConePatch& p = m_system.patches[patch];
    const ConePoints& c = m_system.points[patch];
    Reply& reply = m_replies[patch];
    const Lanes3& arm = p.a ? p.armB : p.armA;
    const Lanes sign = all(p.a ? 1 : -1), hard = (1 / m_give) * c.mass, holds = hard * c.holds, zero{};
    Lanes3 answer = (1 + (1 / m_give - 1) * c.holds) * reply.wish;
    Lanes3 rows[3] = {{holds, zero, zero}, {zero, holds, zero}, {zero, zero, holds}};
    if (reply.slides) {
        const Lanes3 way = reply.c * p.axes[1] + reply.s * p.axes[2], aside = reply.c * p.axes[2] - reply.s * p.axes[1], &e = reply.wish;
        const Lanes across = reply.across / (1 - (1 - m_give) * reply.across), steep = hard * reply.along;
        const Lanes3 pull = steep * (p.axes[0] + p.friction * way), sees = p.axes[0] + reply.right * way, side = (c.mass * across) * aside;
        rows[0] = rows[0] + (pull.x * sees + side.x * aside), rows[1] = rows[1] + (pull.y * sees + side.y * aside), rows[2] = rows[2] + (pull.z * sees + side.z * aside);
        const Lanes forth = ((1 / m_give - 1) * reply.along) * (e.x + reply.right * (reply.c * e.y + reply.s * e.z)), off = ((1 - m_give) * across) * (reply.c * e.z - reply.s * e.y), rub = p.friction * forth;
        reply.across = across, answer = answer + Lanes3{forth, rub * reply.c - off * reply.s, rub * reply.s + off * reply.c};
    }
    reply.wish = answer;
    const Lanes3 force = sign * toWorld(p, c.held - c.start + answer), moment = cross(arm, force);
    const Lanes3 turned[3] = {cross(arm, rows[0]), cross(arm, rows[1]), cross(arm, rows[2])};
    const auto momentOf = [&](const Lanes3 (&of)[3], Lanes3 (&rowsOf)[3]) { // столбцы — r × столбцы of
        const Lanes3 x = cross(arm, {of[0].x, of[1].x, of[2].x}), y = cross(arm, {of[0].y, of[1].y, of[2].y}), z = cross(arm, {of[0].z, of[1].z, of[2].z});
        rowsOf[0] = {x.x, y.x, z.x}, rowsOf[1] = {x.y, y.y, z.y}, rowsOf[2] = {x.z, y.z, z.z};
    };
    Lanes3 linear[3], angular[3];
    momentOf(rows, linear), momentOf(turned, angular);
    const Lanes forces[3] = {force.x, force.y, force.z}, moments[3] = {moment.x, moment.y, moment.z};
    for (int k = 0; k < 3; ++k) to.a[k] += sums(rows[k]), to.b[k] += sums(turned[k], forces[k]), to.c[k] += sums(linear[k]), to.d[k] += sums(angular[k], moments[k]);
}

void ConeLone::step(const Twist& from) {
    const ConeBody& body = m_system.bodies[0];
    const Twist lost = momentum(body, from - m_system.velocity[0]);
    Equations equations;
    for (int k = 0; k < 3; ++k) equations.a[k][k] = body.mass, equations.b[k][3] = lost.linear[k], equations.d[k] = body.inertia[k], equations.d[k][3] = lost.angular[k];
    for (size_t i = 0; i < m_system.patches.size(); ++i) add(i, equations);
    const Twist change = equations.solve();
    const Lanes3 linear = wide(change.linear), angular = wide(change.angular);
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Reply& reply = m_replies[i];
        const Lanes3 u = all(p.a ? 1 : -1) * toAxes(p, linear + cross(angular, p.a ? p.armB : p.armA));
        const Lanes hard = (1 / m_give) * c.mass;
        c.along = c.along + u, c.held = c.held + reply.wish - (hard * c.holds) * u;
        if (!reply.slides) continue;
        const Lanes forth = (hard * reply.along) * (u.x + reply.right * (reply.c * u.y + reply.s * u.z)), off = (c.mass * reply.across) * (reply.c * u.z - reply.s * u.y), rub = p.friction * forth;
        c.held = c.held - Lanes3{forth, rub * reply.c - off * reply.s, rub * reply.s + off * reply.c};
    }
    m_system.velocity[0] = m_system.velocity[0] + change;
}

bool ConeLone::solve(const Twist& from, Real enough) {
    m_replies.resize(m_system.patches.size()), m_enough = enough, m_give = 0;
    const Lanes most = all(enough * enough), fine = all(kFine * kFine) * most;
    bool close = false; // закон соблюдён с точностью enough уже шаг назад
    for (int k = 0;; ++k) {
        LaneMask coarse{}, wrong{};
        for (size_t i = 0; i < m_system.patches.size(); ++i) {
            const Lanes off = look(i);
            coarse |= ~(off <= fine), wrong |= ~(off <= most); // нечисло — тоже мимо
        }
        if (!any(coarse) || (close && !any(wrong))) return true;
        if (k == kSteps) return false;
        m_give = k == kSwings ? kLoose : std::max(kGive, kHarden * m_give);
        close = !any(wrong), step(from);
    }
}

bool ConeLone::settle(const Twist& from, Real share) {
    Twist force[2]{};
    bool calm = true, same = m_system.pure;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        c.held = c.held + m_replies[i].wish, push(p, c.held - c.start, force), p.impulse = all(1 / share) * c.held;
        const Lanes zero{}, bound = p.friction * c.held.x + m_enough * c.mass;
        const LaneMask holds = (c.pull.x > zero) & (c.pull.y * c.pull.y + c.pull.z * c.pull.z <= bound * bound), open = c.held.x <= zero;
        c.grip = pick(holds, all(1), zero), calm = calm && !any(~(holds | open)), same = same && !any(c.grip != c.built);
    }
    m_system.velocity[0] = from + response(m_system.bodies[0], force[0]);
    m_system.fits = m_system.fits && same;
    return calm;
}

} // namespace kp
