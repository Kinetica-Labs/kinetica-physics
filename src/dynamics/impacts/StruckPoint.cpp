#include "StruckPoint.h"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

constexpr int kMostSlidingSteps = 40;       // шагов поиска α у скользящей точки
constexpr Real kConeTolerance = Real(1e-6); // доля предела трения

// Скорость, которую импульс impulse в точке с плечом arm даёт самой этой точке, м/с.
Vector3 responseAt(const ImpactBody& body, Vector3 arm, Vector3 impulse) {
    return body.inverseMass * impulse + (body.inverseInertia * arm.cross(impulse)).cross(arm);
}

void push(ImpactBody& body, Vector3 arm, Vector3 impulse) {
    body.velocity += body.inverseMass * impulse;
    body.spin += body.inverseInertia * arm.cross(impulse);
}

// Единичный вектор поперёк n.
Vector3 across(Vector3 n) {
    const Vector3 side = abs(n.x) < Real(0.5) ? Vector3{0, n.z, -n.y} : Vector3{n.y, -n.x, 0};
    return (1 / side.length()) * side;
}

// Собственный вектор (x, y) симметричной матрицы [[xx, xy], [xy, yy]] при её большем собственном числе.
struct Direction {
    Real x, y;
};
Direction largestAxis(Real xx, Real xy, Real yy) {
    const Real half = (xx - yy) / 2;
    const Real radius = sqrt(half * half + xy * xy);
    const Direction axis = half >= 0 ? Direction{half + radius, xy} : Direction{xy, radius - half};
    const Real length = sqrt(axis.x * axis.x + axis.y * axis.y);
    return length > 0 ? Direction{axis.x / length, axis.y / length} : Direction{1, 0};
}

} // namespace

StruckPoint::StruckPoint(const ImpactPoint& point, const ImpactBodies& bodies, Real bounceSpeed)
    : m_a(point.a), m_b(point.b), m_armA(point.armA), m_armB(point.armB), m_friction(point.friction) {
    const auto response = [&](Vector3 impulse) {
        return responseAt(bodies[size_t(m_a)], m_armA, impulse) + responseAt(bodies[size_t(m_b)], m_armB, impulse);
    };
    const Vector3 n = point.normal;
    const Vector3 u = across(n);
    const Vector3 w = n.cross(u);
    const Vector3 alongN = response(n);
    const Vector3 alongU = response(u);
    const Vector3 alongW = response(w);
    const Real straight = n.dot(alongN);
    const Real couplingU = u.dot(alongN) / straight;
    const Real couplingW = w.dot(alongN) / straight;

    // Податливость поперёк нормали, когда скорость вдоль неё задана. Оси трения — её собственные направления.
    const Real uu = u.dot(alongU) - straight * couplingU * couplingU;
    const Real uw = u.dot(alongW) - straight * couplingU * couplingW;
    const Real ww = w.dot(alongW) - straight * couplingW * couplingW;
    const Direction axis = largestAxis(uu, uw, ww);
    m_axes = {{n, axis.x * u + axis.y * w, axis.x * w - axis.y * u}};
    m_coupling = {0, axis.x * couplingU + axis.y * couplingW, axis.x * couplingW - axis.y * couplingU};
    const Real largest = axis.x * (axis.x * uu + axis.y * uw) + axis.y * (axis.x * uw + axis.y * ww);
    m_softness = {straight, largest, (uu * ww - uw * uw) / largest};

    const Real approach = -n.dot(velocity(bodies));
    m_leaving = approach > bounceSpeed ? point.restitution * approach : Real(0);
}

Vector3 StruckPoint::velocity(const ImpactBodies& bodies) const {
    const ImpactBody& a = bodies[size_t(m_a)];
    const ImpactBody& b = bodies[size_t(m_b)];
    return (b.velocity - a.velocity) + b.spin.cross(m_armB) - a.spin.cross(m_armA);
}

// Импульс {N, P₁, P₂} в осях мира.
Vector3 StruckPoint::momentum(Vector3 impulse) const {
    const Real normal = impulse.x - m_coupling.dot(impulse);
    return normal * m_axes.rows[0] + impulse.y * m_axes.rows[1] + impulse.z * m_axes.rows[2];
}

void StruckPoint::solve(ImpactBodies& bodies) {
    const Vector3 now = m_axes * velocity(bodies); // м/с
    const Real excess = now.x - m_leaving;         // насколько точка уходит быстрее, чем должна, м/с
    const Real straight = m_impulse.x - excess / m_softness.x;

    Vector3 impulse; // точка, которая отскакивает сама, не толкает
    if (straight > 0) {
        // Боковая скорость, которую гасило бы трение: какой она была бы при новом N и без трения.
        const Vector3 drag = m_softness.scaled(m_impulse) - now + excess * m_coupling;
        impulse = {straight, 0, 0};
        if (m_friction > 0) impulse = rubbingImpulse(straight, drag);
    }
    const Vector3 change = impulse - m_impulse;
    if (change.lengthSquare() == 0) return;
    m_impulse = impulse;
    const Vector3 onB = momentum(change);
    push(bodies[size_t(m_a)], m_armA, -onB);
    push(bodies[size_t(m_b)], m_armB, onB);
}

// Импульс точки с трением: Pᵢ = dragᵢ / (sᵢ + α). При α = 0 точка прилипла. Если такое трение выше предела μ Pₙ, она
// скользит, и α подбирается так, чтобы они сравнялись. Корень есть всегда: при α → ∞ трение исчезает. Отношение предела
// к трению почти линейно по α, поэтому шагов Ньютона хватает одного-двух; low и high стерегут корень.
Vector3 StruckPoint::rubbingImpulse(Real straight, Vector3 drag) {
    const Vector3 sticking{straight, drag.y / m_softness.y, drag.z / m_softness.z};
    const Real held = straight - m_coupling.dot(sticking);
    const Real pull = sticking.y * sticking.y + sticking.z * sticking.z;
    if (held > 0 && pull <= m_friction * m_friction * held * held) return sticking;

    constexpr Real kInfinity = std::numeric_limits<Real>::infinity();
    Real low = 0, high = kInfinity;
    Vector3 friction;
    for (int step = 0; step < kMostSlidingSteps; ++step) {
        const Real y = 1 / (m_softness.y + m_slip);
        const Real z = 1 / (m_softness.z + m_slip);
        friction = {0, y * drag.y, z * drag.z};
        const Real normal = straight - m_coupling.dot(friction);
        const Real size = friction.length();
        const Real margin = m_friction * normal / size - 1; // меньше нуля: трение выше предела
        if (abs(margin) <= kConeTolerance) break;
        (margin < 0 ? low : high) = m_slip;

        const Vector3 rate{0, y * friction.y, z * friction.z}; // −dP/dα
        const Real growth = m_friction / size * (m_coupling.dot(rate) + normal * friction.dot(rate) / (size * size));
        const Real next = m_slip - margin / growth;
        const Real between = high < kInfinity ? (low + high) / 2 : 2 * low + m_softness.x;
        m_slip = next > low && next < high ? next : between;
    }
    return {straight, friction.y, friction.z};
}

StruckPoint::Work StruckPoint::work(const ImpactBodies& before, const ImpactBodies& after) const {
    const Vector3 onB = momentum(m_impulse);
    const Real start = onB.dot(velocity(before));
    return {start, (onB.dot(velocity(after)) - start) / 2};
}

} // namespace kp
