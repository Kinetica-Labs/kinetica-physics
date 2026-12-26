// Шаги Ньютона для одного тела на опоре без массы. Каждый шаг так: закон Кулона у каждой точки (evaluateLaw)
// даёт, чего точке не хватает до разрешённой силы и как этот ответ зависит от скорости; точки складываются в
// систему 6 × 6 на изменение скорости тела (assembleEquations, Equations::solve); новые скорости
// пересчитывают импульсы точек (updatePoints). Круг кончается, когда закон соблюдён с заданной точностью.

#include "SingleBodySolver.hpp"
#include "ConeMath.hpp"
#include "math/ForceInline.hpp"

#include <algorithm>

namespace kp {

namespace {

using Twist = SingleBodySolver::Twist;

// Мягкость ε = m / ρ в матрице шага. Ответ от неё не зависит — только путь к нему: у жёсткой матрицы мало
// шагов, но с далёкого начала точки меняют своё дело по кругу. Если за kSwings шагов не сошлось, матрица
// становится мягкой (kLooseSoftness) и затем твердеет в kHardenFactor раз за шаг, пока не вернётся к
// kHardSoftness.
constexpr Real kHardSoftness = Real(5e-4);
constexpr Real kLooseSoftness = Real(0.1);
constexpr Real kHardenFactor = Real(0.1);
constexpr int kSwings = 4;
constexpr int kMaxSteps = 12;

// Доля точности: закон соблюдён грубее — ещё один шаг, иначе покой полз бы со скоростью допуска.
constexpr Real kFineFraction = Real(1e-2);

// Первые три числа сдвинуты по кругу: (x, y, z, w) → (y, z, x, w).
inline Lanes rotated(Lanes a) { return Lanes{a[1], a[2], a[0], a[3]}; }

// Векторное произведение a × b по первым трём числам; четвёртое получается нулём.
inline Lanes crossProduct(Lanes a, Lanes b) { return rotated(a * rotated(b) - rotated(a) * b); }

// У матрицы со строками rows столбцы обратной, умноженной на определитель, — векторные произведения строк.
inline void adjugateColumns(const Lanes (&rows)[3], Lanes (&columns)[3]) {
    columns[0] = crossProduct(rows[1], rows[2]);
    columns[1] = crossProduct(rows[2], rows[0]);
    columns[2] = crossProduct(rows[0], rows[1]);
}

// Матрица [r]× M по строкам: каждый столбец M заменён на r × столбец.
inline void crossColumns(const Lanes3& arm, const Lanes3 (&rows)[3], Lanes3 (&to)[3]) {
    const Lanes3 x = cross(arm, {rows[0].x, rows[1].x, rows[2].x});
    const Lanes3 y = cross(arm, {rows[0].y, rows[1].y, rows[2].y});
    const Lanes3 z = cross(arm, {rows[0].z, rows[1].z, rows[2].z});
    to[0] = {x.x, y.x, z.x};
    to[1] = {x.y, y.y, z.y};
    to[2] = {x.z, y.z, z.z};
}

// Тело острова стоит на месте 0, опора без массы — на месте 1. Если a — опора, тело — сторона b площадки:
// его плечо armB, и импульс площадки достаётся ему с плюсом, иначе с минусом.
inline const Lanes3& bodyArm(const ConePatch& p) { return p.a ? p.armB : p.armA; }
inline Real bodySign(const ConePatch& p) { return p.a ? 1 : -1; }

} // namespace

// Система для изменения скорости тела (Δv, Δω) по всем точкам:
//
//   A Δv + B Δω = f
//   C Δv + D Δω = t
//
// У строк B и D четвёртое число — правая часть (f и t). Определители здесь не страшны: жёсткости тела
// разнятся в тысячи раз, а не в миллиарды.
struct SingleBodySolver::Equations {
    Lanes forceFromLinear[3]{}, forceFromAngular[3]{};   // A и B | f
    Lanes momentFromLinear[3]{}, momentFromAngular[3]{}; // C и D | t

    Twist solve() const;
};

// Шаги идут, пока закон не соблюдён. Круг решён, если у всех точек расхождение мельче kFineFraction допуска,
// или если оно было в допуске уже шаг назад и осталось.
bool SingleBodySolver::solve(const Twist& from, Real tolerance) {
    m_replies.resize(m_system.patches.size());
    m_tolerance = tolerance;
    m_softness = 0;
    const Lanes squaredTolerance = all(tolerance * tolerance);
    const Lanes squaredFine = all(kFineFraction * kFineFraction) * squaredTolerance;
    bool wasClose = false; // закон соблюдён с точностью tolerance уже шаг назад
    for (int k = 0;; ++k) {
        LaneMask isCoarse{}; // закон нарушен больше, чем на kFineFraction допуска
        LaneMask isWrong{};  // закон нарушен больше допуска
        for (size_t i = 0; i < m_system.patches.size(); ++i) {
            const Lanes violation = evaluateLaw(i);
            isCoarse |= ~(violation <= squaredFine);
            isWrong |= ~(violation <= squaredTolerance); // нечисло — тоже мимо
        }
        if (!any(isCoarse) || (wasClose && !any(isWrong))) return true;
        if (k == kMaxSteps) return false;
        m_softness = k == kSwings ? kLooseSoftness : std::max(kHardSoftness, kHardenFactor * m_softness);
        m_stiffness = 1 / m_softness;
        wasClose = !any(isWrong);
        step(from);
    }
}

// v = from + M⁻¹ Jᵀ (λ − λ₀): общий импульс не теряется. Держит точка или нет, решает опора, которая вышла.
bool SingleBodySolver::commitSolution(const Twist& from, Real share) {
    Twist force[2]{}; // тело и опора без массы
    bool noneSliding = true;
    bool matchesFactor = m_system.isHoldingOnly;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        c.currentImpulse = c.currentImpulse + m_replies[i].lawGap;
        accumulateImpulses(p, c.currentImpulse - c.startImpulse, force);
        p.impulse = all(1 / share) * c.currentImpulse;
        const Lanes zero{};
        const Lanes bound = p.friction * c.currentImpulse.x + m_tolerance * c.effectiveMass;
        const Lanes tangent = c.projectionInput.y * c.projectionInput.y + c.projectionInput.z * c.projectionInput.z;
        const LaneMask holds = (c.projectionInput.x > zero) & (tangent <= bound * bound);
        const LaneMask open = c.currentImpulse.x <= zero;
        c.holding = pick(holds, all(1), zero);
        noneSliding = noneSliding && !any(~(holds | open));
        matchesFactor = matchesFactor && !any(c.holding != c.holdingInFactor);
    }
    m_system.velocity[0] = from + velocityFromMomentum(m_system.bodies[0], force[0]);
    m_system.isFactorForHolding = m_system.isFactorForHolding && matchesFactor;
    return noneSliding;
}

void SingleBodySolver::step(const Twist& from) {
    const Twist change = assembleEquations(from).solve();
    updatePoints(change);
    m_system.velocity[0] = m_system.velocity[0] + change;
}

SingleBodySolver::Equations SingleBodySolver::assembleEquations(const Twist& from) {
    const ConeBody& body = m_system.bodies[0];
    const Twist missingMomentum = momentum(body, from - m_system.velocity[0]);
    Equations equations;
    for (int k = 0; k < 3; ++k) {
        equations.forceFromLinear[k][k] = body.mass;
        equations.forceFromAngular[k][3] = missingMomentum.linear[k];
        equations.momentFromAngular[k] = body.inertia[k];
        equations.momentFromAngular[k][3] = missingMomentum.angular[k];
    }
    for (size_t i = 0; i < m_system.patches.size(); ++i) addPoint(i, equations);
    return equations;
}

// Изменение импульса точки Δλ = S e − K Δu, где e — lawGap, K = m / ε у держащей точки, а S = I + (1/ε − 1) P.
// Телу достаются Jᵀ K J и Jᵀ (λ − λ₀ + S e): в lawGap остаётся S e.
KP_FORCE_INLINE void SingleBodySolver::addPoint(size_t patch, Equations& to) {
    const ConePatch& p = m_system.patches[patch];
    const ConePoints& c = m_system.points[patch];
    Reply& reply = m_replies[patch];
    const Lanes3& arm = bodyArm(p);
    const Lanes sign = all(bodySign(p));
    const Lanes pointStiffness = m_stiffness * c.effectiveMass;
    const Lanes holds = pointStiffness * c.insideCone;
    const Lanes zero{};
    // K — жёсткость точки в осях мира, по строкам.
    Lanes3 stiffnessRows[3] = {{holds, zero, zero}, {zero, holds, zero}, {zero, zero, holds}};
    Lanes3 answer = (1 + (m_stiffness - 1) * c.insideCone) * reply.lawGap;
    if (reply.isSliding) addSlidingPoint(p, c, reply, stiffnessRows, answer);
    reply.lawGap = answer;

    // Вклад точки: A += K, B += r × K, C += [r]× K, D += [r]× (r × K); справа — её сила и момент.
    const Lanes3 force = sign * toWorld(p, c.currentImpulse - c.startImpulse + answer);
    const Lanes3 moment = cross(arm, force);
    const Lanes3 forceFromAngularRows[3] = {cross(arm, stiffnessRows[0]), cross(arm, stiffnessRows[1]),
                                            cross(arm, stiffnessRows[2])};
    Lanes3 momentFromLinearRows[3], momentFromAngularRows[3];
    crossColumns(arm, stiffnessRows, momentFromLinearRows);
    crossColumns(arm, forceFromAngularRows, momentFromAngularRows);
    const Lanes forces[3] = {force.x, force.y, force.z};
    const Lanes moments[3] = {moment.x, moment.y, moment.z};
    for (int k = 0; k < 3; ++k) {
        to.forceFromLinear[k] += sums(stiffnessRows[k]);
        to.forceFromAngular[k] += sums(forceFromAngularRows[k], forces[k]);
        to.momentFromLinear[k] += sums(momentFromLinearRows[k]);
        to.momentFromAngular[k] += sums(momentFromAngularRows[k], moments[k]);
    }
}

// Слагаемые скользящей точки: её производная — along g eᵀ + across h hᵀ — прибавляется к K, а ответ S e
// получает поправку (1/ε − 1) P e. Собственное число q поперёк скольжения входит как q / (1 − (1 − ε) q); его
// же использует updatePoints, поэтому acrossWeight хранит смягчённое число.
KP_FORCE_INLINE void SingleBodySolver::addSlidingPoint(const ConePatch& p, const ConePoints& c, Reply& reply,
                                                       Lanes3 (&stiffnessRows)[3], Lanes3& answer) const {
    const Lanes pointStiffness = m_stiffness * c.effectiveMass;
    const Lanes3 slidingDirection = reply.directionY * p.axes[1] + reply.directionZ * p.axes[2];
    const Lanes3 perpendicular = reply.directionY * p.axes[2] - reply.directionZ * p.axes[1];
    const Lanes3& e = reply.lawGap;
    const Lanes softenedAcross = reply.acrossWeight / (1 - (1 - m_softness) * reply.acrossWeight);
    const Lanes alongStiffness = pointStiffness * reply.alongWeight;
    const Lanes3 weightedG = alongStiffness * (p.axes[0] + p.friction * slidingDirection); // g в осях мира, с весом
    const Lanes3 rowDirection = p.axes[0] + reply.tangentCoupling * slidingDirection;      // e в осях мира
    const Lanes3 weightedH = (c.effectiveMass * softenedAcross) * perpendicular;           // h в осях мира, с весом
    stiffnessRows[0] = stiffnessRows[0] + (weightedG.x * rowDirection + weightedH.x * perpendicular);
    stiffnessRows[1] = stiffnessRows[1] + (weightedG.y * rowDirection + weightedH.y * perpendicular);
    stiffnessRows[2] = stiffnessRows[2] + (weightedG.z * rowDirection + weightedH.z * perpendicular);

    const Lanes alongScale = ((m_stiffness - 1) * reply.alongWeight) *
                             (e.x + reply.tangentCoupling * (reply.directionY * e.y + reply.directionZ * e.z));
    const Lanes acrossScale = ((1 - m_softness) * softenedAcross) * (reply.directionY * e.z - reply.directionZ * e.y);
    const Lanes alongTangent = p.friction * alongScale;
    reply.acrossWeight = softenedAcross;
    answer = answer + Lanes3{alongScale, alongTangent * reply.directionY - acrossScale * reply.directionZ,
                             alongTangent * reply.directionZ + acrossScale * reply.directionY};
}

// Скорости и импульсы точек после шага тела: скорость меняется на J Δv, импульс — на S e − K Δu.
void SingleBodySolver::updatePoints(const Twist& change) {
    const Lanes3 linear = wide(change.linear);
    const Lanes3 angular = wide(change.angular);
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Reply& reply = m_replies[i];
        const Lanes3 u = all(bodySign(p)) * toAxes(p, linear + cross(angular, bodyArm(p)));
        const Lanes pointStiffness = m_stiffness * c.effectiveMass;
        c.axisVelocity = c.axisVelocity + u;
        c.currentImpulse = c.currentImpulse + reply.lawGap - (pointStiffness * c.insideCone) * u;
        if (!reply.isSliding) continue;
        const Lanes alongScale = (pointStiffness * reply.alongWeight) *
                                 (u.x + reply.tangentCoupling * (reply.directionY * u.y + reply.directionZ * u.z));
        const Lanes acrossScale = (c.effectiveMass * reply.acrossWeight) *
                                  (reply.directionY * u.z - reply.directionZ * u.y);
        const Lanes alongTangent = p.friction * alongScale;
        c.currentImpulse = c.currentImpulse - Lanes3{alongScale,
                                                     alongTangent * reply.directionY - acrossScale * reply.directionZ,
                                                     alongTangent * reply.directionZ + acrossScale * reply.directionY};
    }
}

// Ответ закона на y = λ − m u: чего точке не хватает до разрешённой силы (lawGap), и его производная. Ответ
// функции — квадрат расхождения, м²/с².
KP_FORCE_INLINE Lanes SingleBodySolver::evaluateLaw(size_t patch) {
    const Lanes& friction = m_system.patches[patch].friction;
    ConePoints& c = m_system.points[patch];
    Reply& reply = m_replies[patch];
    const Lanes3 y = c.currentImpulse - c.effectiveMass * c.axisVelocity;
    const Lanes zero{};
    const Lanes one = all(1);
    const Lanes squaredTangent = y.y * y.y + y.z * y.z;
    const Lanes limit = friction * y.x;
    const LaneMask inside = (y.x > zero) & (squaredTangent <= limit * limit);
    // При y.x ≤ 0 точка открыта, если она скользила до толчка или лежит в двойственном конусе;
    // иначе она на поверхности.
    const LaneMask wasSliding = c.wasSliding > zero;
    const LaneMask surface = ~inside &
                             ((y.x > zero) | (~wasSliding & (friction * friction * squaredTangent > y.x * y.x)));
    c.projectionInput = y;
    c.insideCone = pick(inside, one, zero);
    reply.isSliding = any(surface);
    Lanes3 projection = pick(inside, y, Lanes3{});
    if (reply.isSliding) {
        const Lanes tangent = root(squaredTangent);
        const Lanes inverse = one / pick(tangent > zero, tangent, one);
        reply.directionY = inverse * y.y;
        reply.directionZ = inverse * y.z;
        reply.tangentCoupling = pick(wasSliding, zero, friction);
        const Lanes along = pick(surface, one / (one + reply.tangentCoupling * friction), zero);
        const Lanes normal = along * (y.x + reply.tangentCoupling * tangent);
        const Lanes projectedTangent = friction * normal;
        reply.alongWeight = along;
        reply.acrossWeight = projectedTangent * inverse;
        projection = projection +
                     Lanes3{normal, projectedTangent * reply.directionY, projectedTangent * reply.directionZ};
    }
    reply.lawGap = projection - c.currentImpulse;
    return dot(reply.lawGap, reply.lawGap) * c.inverseEffectiveMass * c.inverseEffectiveMass;
}

// Сначала A⁻¹ (B | f) по векторным произведениям строк A, потом дополнение Шура D − C A⁻¹ B | t − C A⁻¹ f
// даёт Δω, и наконец Δv = A⁻¹ f − A⁻¹ B Δω.
Twist SingleBodySolver::Equations::solve() const {
    Lanes cofactors[3];
    adjugateColumns(forceFromLinear, cofactors);
    const Lanes inverseDeterminant = all(1 / sum(forceFromLinear[0] * cofactors[0]));
    Lanes linearRows[3]; // A⁻¹ (B | f)
    for (int i = 0; i < 3; ++i)
        linearRows[i] = inverseDeterminant *
                        (all(cofactors[0][i]) * forceFromAngular[0] + all(cofactors[1][i]) * forceFromAngular[1] +
                         all(cofactors[2][i]) * forceFromAngular[2]);

    Lanes schur[3]; // D − C A⁻¹ B | t − C A⁻¹ f
    for (int k = 0; k < 3; ++k)
        schur[k] = momentFromAngular[k] -
                   (all(momentFromLinear[k][0]) * linearRows[0] + all(momentFromLinear[k][1]) * linearRows[1] +
                    all(momentFromLinear[k][2]) * linearRows[2]);
    Lanes schurCofactors[3];
    adjugateColumns(schur, schurCofactors);
    Twist answer;
    answer.angular = all(1 / sum(schur[0] * schurCofactors[0])) *
                     (all(schur[0][3]) * schurCofactors[0] + all(schur[1][3]) * schurCofactors[1] +
                      all(schur[2][3]) * schurCofactors[2]);

    constexpr Lanes threeAxes{1, 1, 1, 0};
    constexpr Lanes rightSide{0, 0, 0, 1};
    const Lanes minusAngular = rightSide - threeAxes * answer.angular; // (−Δω, 1)
    answer.linear = sums({linearRows[0] * minusAngular, linearRows[1] * minusAngular, linearRows[2] * minusAngular});
    return answer;
}

} // namespace kp
