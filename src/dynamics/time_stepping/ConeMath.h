#pragma once
// Действия над площадкой и телом острова: скорости точек, импульсы телам, ближайшая точка конуса трения и её производная.

#include <dynamics/time_stepping/ConeSystem.h>

namespace kp {

constexpr Real kHard = Real(1e-6), kSoft = Real(1e-2); // m/ρ: ответ покоя и ответ удара
constexpr Real kTouch = Real(1e-6); // доля скорости, которую дают касания или силы: открытая точка сближается медленнее — ещё открыта

inline ConeSystem::Twist operator+(const ConeSystem::Twist& a, const ConeSystem::Twist& b) { return {a.linear + b.linear, a.angular + b.angular}; }
inline ConeSystem::Twist operator-(const ConeSystem::Twist& a, const ConeSystem::Twist& b) { return {a.linear - b.linear, a.angular - b.angular}; }
inline ConeSystem::Twist operator*(Lanes s, const ConeSystem::Twist& a) { return {s * a.linear, s * a.angular}; }
inline Real dot(const ConeSystem::Twist& a, const ConeSystem::Twist& b) { return sum(a.linear * b.linear + a.angular * b.angular); }
inline ConeSystem::Twist momentum(const ConeBody& body, const ConeSystem::Twist& v) { return {all(body.mass) * v.linear, blend(body.inertia, v.angular)}; }
inline ConeSystem::Twist response(const ConeBody& body, const ConeSystem::Twist& p) { return {all(body.lightness) * p.linear, blend(body.inverseInertia, p.angular)}; }

// Скорость тела к касаниям толчка в долю подшага part: затухание и силы.
inline Lanes slowed(Lanes damp, Real part) { return part == 1 ? damp : 1 / (1 + part * (1 / damp - 1)); }
inline ConeSystem::Twist freed(const ConeBody& body, Real part) {
    return {slowed(body.damp.linear, part) * body.velocity.linear + part * body.gain.linear, slowed(body.damp.angular, part) * body.velocity.angular + part * body.gain.angular};
}

// Векторы точек: из осей мира — вдоль осей каждой точки, и обратно.
inline Lanes3 toAxes(const ConePatch& p, const Lanes3& u) { return {dot(p.axes[0], u), dot(p.axes[1], u), dot(p.axes[2], u)}; }
inline Lanes3 toWorld(const ConePatch& p, const Lanes3& u) { return u.x * p.axes[0] + u.y * p.axes[1] + u.z * p.axes[2]; }

// Скорость точек вдоль осей при скоростях тел v.
inline Lanes3 speed(const ConePatch& p, const ConeSystem::Twist* v) {
    const ConeSystem::Twist &a = v[p.a], &b = v[p.b];
    return toAxes(p, (wide(b.linear) - wide(a.linear)) + (cross(wide(b.angular), p.armB) - cross(wide(a.angular), p.armA)));
}

// Импульсы точек — телам: сила и момент, Jᵀ λ.
inline void push(const ConePatch& p, const Lanes3& impulse, ConeSystem::Twist* force) {
    const Lanes3 world = toWorld(p, impulse);
    const Lanes linear = sums(world);
    force[p.a].linear -= linear, force[p.a].angular -= sums(cross(p.armA, world));
    force[p.b].linear += linear, force[p.b].angular += sums(cross(p.armB, world));
}

// Скорость, с которой точка вправе сблизиться за подшаг.
inline Lanes room(const ConePatch& p, const ConePoints& c, Real substep) { return larger(p.gap - c.thin, Lanes{}) * (1 / substep); }

// Слагаемое b скорости точек, от скоростей тел не зависящее.
inline Lanes3 allowed(const ConePatch& p, const ConePoints& c, Real substep) {
    Lanes3 b = p.carry + p.bend;
    b.x += room(p, c, substep);
    return b;
}

// Силы, которые закон Кулона разрешает точке. Стоящей (lift = μ) — конус |λ_t| ≤ μ λ_n: равновесие, если оно есть, найдётся (Моро).
// Скользящей (lift = 0) — цилиндр λ_n ≥ 0, |λ_t| ≤ limit: опора трения не замечает, и тело не всплывает. Ответ точки на y — ближайшая к y
// разрешённая сила: сама y (inside), ноль (open) или точка на поверхности.
struct ConePlaces {
    LaneMask inside, open;
};
inline ConePlaces placesOf(const ConePoints& c, const Lanes3& y, const Lanes& friction) {
    const Lanes tangent = y.y * y.y + y.z * y.z, zero{}, most = pick(c.lift > zero, friction * y.x, c.limit);
    return {(y.x > zero) & (tangent <= most * most), (y.x <= zero) & ((c.lift > zero) | (c.limit <= zero)) & (c.lift * c.lift * tangent <= y.x * y.x)};
}

// Точка на поверхности: нормальная часть ответа и доля касательной.
struct ConeFace {
    Lanes normal, share;
};
inline ConeFace faceOf(const ConePoints& c, Lanes along, Lanes tangent, const Lanes& friction) {
    const Lanes zero{}, one = all(1), normal = larger((along + c.lift * tangent) / (one + c.lift * c.lift), zero);
    return {normal, smaller(pick(c.lift > zero, friction * normal, c.limit) / pick(tangent > zero, tangent, one), one)};
}

// Корень и деление нужны только поверхности.
inline Lanes3 nearest(const ConePoints& c, const Lanes3& y, const Lanes& friction) {
    const auto [inside, open] = placesOf(c, y, friction);
    if (!any(~(inside | open))) return pick(inside, y, Lanes3{});
    const auto [normal, share] = faceOf(c, y.x, root(y.y * y.y + y.z * y.z), friction);
    return pick(inside, y, pick(open, Lanes3{}, Lanes3{normal, share * y.y, share * y.z}));
}

// Ответ на pull — в to; что точки делают — в holds и act, у скользящих производная — в slope.
inline void settlePull(ConePoints& c, const Lanes& friction, Lanes3& to) {
    const Lanes3& y = c.pull;
    const auto [inside, open] = placesOf(c, y, friction);
    const Lanes zero{}, one = all(1);
    c.holds = pick(inside, one, zero), to = pick(inside, y, Lanes3{});
    c.act = any(inside) ? ConePoints::Act::holds : ConePoints::Act::open;
    const LaneMask surface = ~(inside | open);
    if (!any(surface)) return;
    c.act = ConePoints::Act::slides;
    const Lanes tangent = root(y.y * y.y + y.z * y.z), inverse = one / pick(tangent > zero, tangent, one);
    const auto [normal, share] = faceOf(c, y.x, tangent, friction);
    const LaneMask sideways = (c.lift <= zero) & (y.x <= zero); // тела расходятся, а трение цилиндра ещё есть: опоры в производной нет
    c.slope = {inverse * y.y, inverse * y.z, pick(sideways, zero, one), pick(sideways, one, c.lift), Lanes{}, pick(surface, share, zero)};
    c.slope.along = pick(surface, pick(sideways, pick(tangent <= c.limit, one, zero), one / (one + c.lift * c.lift)), zero);
    to = to + pick(surface, Lanes3{normal, share * y.y, share * y.z}, Lanes3{});
}

// Чего точки хотят при импульсах held и скоростях along, если шагнуть долей их массы: единица, а shared — split. Ответ — квадраты
// расхождения, м²/с².
inline Lanes look(ConePoints& c, const Lanes& friction, Real softness, bool shared) {
    c.own = shared ? c.split : all(1);
    c.pull = c.held - c.own * (c.mass * c.along + all(softness) * (c.held - c.start)), settlePull(c, friction, c.trial);
    const Lanes3 wrong = c.trial - c.held;
    const Lanes scale = shared ? c.inverse / c.own : c.inverse;
    return dot(wrong, wrong) * scale * scale;
}

// В готовом разложении: импульсы идут своими переменными, и собственное число q поперёк скольжения становится ε q / (1 − (1 − ε) q).
inline ConeSlope eased(const ConeSlope& s, Lanes softness) { return {s.c, s.s, s.up, s.lift, s.along, softness * s.across / (1 - (1 - softness) * s.across)}; }

// Производная ответа на e.
inline Lanes3 bent(const ConeSlope& s, const Lanes3& e) {
    const Lanes along = s.along * (s.up * e.x + s.lift * (s.c * e.y + s.s * e.z)), across = s.across * (s.c * e.z - s.s * e.y), pull = s.lift * along;
    return {s.up * along, s.c * pull - s.s * across, s.s * pull + s.c * across};
}

} // namespace kp
