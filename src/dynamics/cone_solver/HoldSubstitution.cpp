#include "HoldSubstitution.hpp"
#include "ConeMath.hpp"

#include <algorithm>
#include <limits>

namespace kp {

namespace {

using Twist = ConeSystem::Twist;

// Допуск у края конуса, доля скорости от импульсов: держащая точка, вышедшая за край меньше чем на него,
// ещё на краю, а не за ним.
constexpr Real kEdgeShare = Real(1e-5);
// Путь до края конуса, в скоростях, составляет долю 1 / √(1 + μ²) от запаса μ λₙ − |λₜ|; при μ ≤ √3 эта
// доля не меньше половины, поэтому накатом можно пройти не больше половины запаса.
constexpr Real kSlackShare = Real(0.5);
// Подстановок сверх первой: каждая уменьшает ползание держащих точек в тысячи раз.
constexpr int kExtraSubstitutions = 2;

// Удар: подстановка меняет скорости тел сильнее, чем это делает покой.
bool isImpact(const ConeSystem& system, Real forceSpeed) {
    Real largestChange = 0;
    for (size_t b = 0; b < system.bodies.size(); ++b) {
        const Twist change = system.solveVector[b] - system.velocity[b];
        largestChange = std::max(largestChange,
                                 sqrt(sum(change.linear * change.linear)) +
                                     system.bodies[b].largestArm * sqrt(sum(change.angular * change.angular)));
    }
    return largestChange > kImpactSpeedRatio * forceSpeed;
}

} // namespace

// Точки держат или открыты, как в прошлый толчок: (M + Jᵀ ρ J) v = M v₀ − Jᵀ ρ b — одна подстановка. Держащая
// точка ползёт при этом со скоростью ε (λ − λ₀) / m. Под тонной и после рывка, когда прежние импульсы не
// годятся, это ползание снимает ещё одна подстановка, начатая с найденного ответа. false — какая-то точка
// просит другого: соскальзывает, отрывается или коснулась.
bool HoldSubstitution::hold() {
    m_system.setSoftness(kRestSoftness);
    if (!m_system.isFactorForHolding) m_system.factorHolding();

    for (int left = kExtraSubstitutions;; --left) {
        Real creep = substitute();
        // В ударе дуги поворота плеч нет (ConeKick::turnArms): подставить заново без неё.
        if (m_kick.isTurning && isImpact(m_system, m_kick.forceSpeed)) {
            m_kick.turnArms(m_system, false);
            creep = substitute();
        }
        if (creep < 0) return false;

        acceptHolding();
        if (!left || creep <= m_kick.standingSpeed()) break;
        m_system.velocity = m_system.solveVector;
    }
    commitHolding();
    return true;
}

// Одна подстановка. Ответ — скорости тел в solveVector и импульсы, скорости и зазор после подшага у каждой
// точки. Возвращается наибольшая скорость держащих точек, м/с; меньше нуля — точки не подчинились.
Real HoldSubstitution::substitute() {
    solveHoldingSystem();
    const Real creep = answerPoints();
    return isAnswerObeyed() ? creep : -1;
}

// Правая часть M v₀ − Jᵀ ρ b собирается здесь, а решение берёт готовое разложение.
void HoldSubstitution::solveHoldingSystem() {
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_system.solveVector[b] = momentum(m_system.bodies[b], m_system.velocity[b]);

    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePoints& points = m_system.points[i];
        const Lanes3 b = biasVelocity(m_system.patches[i], points, m_system.substep);
        if (any((b.x != Lanes{}) | (b.y != Lanes{}) | (b.z != Lanes{})))
            accumulateImpulses(m_system.patches[i], -points.holding * points.stiffness * b,
                               m_system.solveVector.data());
    }
    m_system.solve();
}

// Скорость, импульс и зазор после подшага у каждой точки по ответу подстановки. Ответ — наибольшая скорость
// держащих точек, м/с.
Real HoldSubstitution::answerPoints() {
    Lanes creepSquared{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& patch = m_system.patches[i];
        ConePoints& points = m_system.points[i];
        const Lanes zero{};
        // u — вместе с разрешённым сближением
        const Lanes3 u = relativePointVelocity(patch, m_system.solveVector.data()) +
                         biasVelocity(patch, points, m_system.substep);
        points.holdingVelocity = u;
        points.holdingImpulse = points.holding * (all(m_kick.share) * patch.impulse - points.stiffness * u);
        creepSquared = larger(creepSquared, points.holding * dot(u, u));
        points.nextSeparation = patch.separation;
        if (m_kick.bodiesMove)
            points.nextSeparation = patch.separation +
                                    points.live * (m_system.substep * u.x -
                                                   larger(patch.separation - points.touchSeparation, zero));
        // Опора без массы, которая движется, не оставляет запаса накату (isAnswerObeyed).
        m_hasMovingSupport |= any((patch.drivenVelocity.x != zero) | (patch.drivenVelocity.y != zero) |
                                  (patch.drivenVelocity.z != zero));
    }
    return sqrt(largest(creepSquared));
}

// Подчинились ли точки подстановке: держащая не должна выйти за конус, а открытая — сойтись с телом. Если да,
// запоминается запас накату — путь до ближайшего края конуса или касания — и наименьший зазор после подшага.
bool HoldSubstitution::isAnswerObeyed() {
    LaneMask isDisobeying{};
    Lanes leastSlack = all(std::numeric_limits<Real>::infinity());
    Lanes deepest{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& patch = m_system.patches[i];
        const ConePoints& points = m_system.points[i];
        const Lanes zero{};
        const Lanes3& u = points.holdingVelocity;
        const Lanes coneSlack = (patch.friction * points.holdingImpulse.x -
                                 root(points.holdingImpulse.y * points.holdingImpulse.y +
                                      points.holdingImpulse.z * points.holdingImpulse.z)) *
                                (m_system.softness * points.inverseEffectiveMass);
        // Сочленение не соскользнёт, но накат не видит, как поворачиваются его плечи: далеко ему нельзя.
        const Lanes edgeSlack = pick(points.isLocked, points.touchSeparation * (1 / m_system.substep), coneSlack);
        const Lanes touchSlack = pick(
            points.live > zero, larger(points.nextSeparation - points.touchSeparation, zero) * (1 / m_system.substep),
            leastSlack);
        isDisobeying |= (points.holding > zero) &
                        (edgeSlack < all(-kEdgeShare * m_kick.contactSpeed * m_system.softness));
        isDisobeying |= (points.holding == zero) &
                        (points.effectiveMass * u.x < all(-kTouchTolerance * m_kick.share * largest(patch.impulse.x)));
        leastSlack = smaller(leastSlack, pick(points.holding > zero, edgeSlack * (1 / m_kick.share), touchSlack));
        deepest = smaller(deepest, points.nextSeparation);
    }
    if (any(isDisobeying)) return false;

    m_kick.slack = m_hasMovingSupport ? Real(0) : kSlackShare * least(leastSlack);
    m_deepest = least(deepest);
    return true;
}

// Ответ подстановки — телам и точкам: импульсы за целый подшаг и прибавка скорости от них.
void HoldSubstitution::acceptHolding() {
    for (size_t i = 0; i < m_system.patches.size(); ++i)
        m_system.patches[i].impulse = all(1 / m_kick.share) * m_system.points[i].holdingImpulse;
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_kick.contactGain[b] = m_kick.contactGain[b] +
                                all(1 / m_kick.share) * (m_system.solveVector[b] - m_system.velocity[b]);
    m_kick.measureContactSpeed();
}

// Подстановки кончились: тела получают скорости, площадки — зазоры после подшага.
void HoldSubstitution::commitHolding() {
    for (size_t i = 0; i < m_system.patches.size(); ++i)
        m_system.patches[i].separation = m_system.points[i].nextSeparation;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.bodies[b].velocity = m_system.solveVector[b];
    m_kick.maxPointTravel = m_system.substep * m_system.pointSpeedBound(m_system.solveVector);
}

} // namespace kp
