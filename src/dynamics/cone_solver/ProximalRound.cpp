// Круг решает задачу в скоростях тел и записывает ответ точкам. Главный путь — прямо-двойственные прыжки
// Ньютона (solvePrimalDual); если они не сходятся, идёт шаг Ньютона с поиском вдоль направления
// (solveByLineSearch). commitSolution записывает найденное: импульсы — площадкам, скорости — телам, каждой
// точке — что она делает.

#include "ProximalRound.hpp"
#include "ConeMath.hpp"

#include <algorithm>
#include <limits>

namespace kp {

namespace {

// Круг решён, когда нарушение закона меньше этой доли начального; у круга покоя доля больше. Круги сходятся
// при любой доле меньше единицы (Solodov, Svaiter 1999).
constexpr Real kSolvedFraction = Real(1e-2);
constexpr Real kQuietFraction = Real(0.3);

constexpr Real kSpeedFloor = Real(1e-5);    // доля скорости острова: точнее круг не решается
constexpr Real kReuseDecrease = Real(0.25); // разложение годится, пока остаток убывает хотя бы во столько раз
constexpr Real kFlatSlope = Real(0.1);      // шаг найден: производная цели не больше этой доли начальной
constexpr int kMaxLeaps = 8;                // прямо-двойственных прыжков, не больше
constexpr int kMaxStalls = 3;               // прыжков подряд без нового наименьшего расхождения: не сойдётся

// Поиск доли шага идёт по секущей, а каждый третий раз пополам, чтобы секущая не застряла у края отрезка.
constexpr int kMaxRefinements = 40;
constexpr int kBisectEvery = 3;

// Импульс, который остановил бы все тела острова при скоростях v: Σ m √(|v|² + r² |ω|²), Н·с.
Real impulseToStop(const StepArray<ConeBody>& bodies, const StepArray<ConeSystem::Twist>& v) {
    Real total = 0;
    for (size_t b = 0; b < bodies.size(); ++b) {
        const ConeBody& body = bodies[b];
        const Real squaredLinear = sum(v[b].linear * v[b].linear);
        const Real squaredAngular = sum(v[b].angular * v[b].angular);
        total += body.mass * sqrt(squaredLinear + body.largestArm * body.largestArm * squaredAngular);
    }
    return total;
}

// Держит ли точка после круга: projectionInput лежит внутри конуса с запасом на точность круга tolerance.
// Предел трения скользящей точки считается по найденной опоре currentImpulse.x.
LaneMask holdsAfterRound(const ConePoints& c, const Lanes& friction, Real tolerance) {
    const Lanes zero{};
    const Lanes limit = friction * pick(c.coneFriction > zero, c.projectionInput.x, c.currentImpulse.x);
    const Lanes tangent = c.projectionInput.y * c.projectionInput.y + c.projectionInput.z * c.projectionInput.z;
    const Lanes bound = limit + tolerance * c.effectiveMass;
    return ((c.projectionInput.x > zero) & (tangent <= bound * bound)) | c.isLocked;
}

// Образ вектора e под производной проекции точки: у держащих полос это сам e, у скользящих к нему
// добавляется производная на поверхности конуса.
inline Lanes3 projectionDerivativeOf(const ConeSystem& system, size_t patch, const Lanes3& e) {
    const ConePoints& c = system.points[patch];
    Lanes3 image = c.holdingInFactor * e;
    if (c.state == ConePoints::State::Sliding) image = image + applyDerivative(system.derivatives[patch], e);
    return image;
}

} // namespace

void ProximalRound::setTolerance(Real violation, Real speedScale, bool isQuiet) {
    m_startViolation = violation;
    m_tolerance = std::max((isQuiet ? kQuietFraction : kSolvedFraction) * violation, kSpeedFloor * speedScale);
    m_needsStep = isQuiet;
}

void ProximalRound::restart() {
    m_system.velocity = m_startVelocity;
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.axisVelocity = relativePointVelocity(m_system.patches[i], m_system.velocity.data()) + c.bias;
        c.currentImpulse = c.startImpulse;
        worst = larger(worst, lawViolationSquared(c, m_system.patches[i].friction, m_system.softness, false));
    }
    m_startViolation = sqrt(largest(worst));
}

bool ProximalRound::holdingAnswerIsCloser(Real violation) const {
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePoints& c = m_system.points[i];
        const Lanes3 gap = projectOntoCoulomb(c, c.holdingImpulse - c.effectiveMass * c.holdingVelocity,
                                              m_system.patches[i].friction) -
                           c.holdingImpulse;
        worst = larger(worst, dot(gap, gap) * c.inverseEffectiveMass * c.inverseEffectiveMass);
    }
    return sqrt(largest(worst)) < violation;
}

// Каждый прыжок — шаг Ньютона по телам (newtonStep) и пересчёт точек (updatePoints). Что делает точка, решает
// y = λ − m (u + (λ − λ₀) / ρ), а не λ₀ − ρ u: жёсткость ρ не раздувает малую скорость до смены состояния.
//
// Если прыжок не приблизил к закону, масса тела делится между всеми его точками (mass splitting, Tonge и др.
// 2012): вместе их ответы тело не перебрасывают, и трение восьми точек лёгкого кубика не гоняет его
// туда-сюда. Равновесие M (v − v₀) = Jᵀ (λ − λ₀) при этом держится точно.
bool ProximalRound::solvePrimalDual(int maxSteps, bool startsFromHolding) {
    const Real firstViolation = startsFromHolding ? startFromHolding() : m_startViolation;
    Real violation = firstViolation;
    Real leastViolation = std::numeric_limits<Real>::infinity();
    int stalls = 0; // прыжков подряд без нового наименьшего расхождения
    for (int leap = 0;; ++leap) {
        if (leap > 0) {
            violation = updatePoints(stalls > 0);
            stalls = violation < leastViolation ? 0 : stalls + 1;
            leastViolation = std::min(leastViolation, violation);
        }
        if (violation <= m_tolerance && (leap > 0 || !m_needsStep)) {
            for (ConePoints& c : m_system.points) c.currentImpulse = c.projected;
            m_residual = violation;
            return true;
        }
        if (leap == std::min(maxSteps, kMaxLeaps) || stalls >= kMaxStalls) break;
        newtonStep();
        ++newtonSteps;
    }
    m_hasDiverged = violation > firstViolation;
    m_system.isFactorValid = false;
    return false;
}

// Начало — готовое решение соседней задачи (ConeSolver::hold): его импульсы и скорости уравновешены. Опора
// скользящих точек — тоже оттуда: оно знает вес груза сверху. У заклиненных тел точки распирают друг друга
// как угодно сильно, поэтому опора не больше импульса, который остановил бы остров целиком.
Real ProximalRound::startFromHolding() {
    const Real stopImpulse = impulseToStop(m_system.bodies, m_startVelocity);
    m_system.velocity = m_system.solveVector;
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const Lanes& friction = m_system.patches[i].friction;
        ConePoints& c = m_system.points[i];
        c.currentImpulse = c.holdingImpulse;
        c.axisVelocity = c.holdingVelocity;
        c.cylinderLimit = larger(c.cylinderLimit, friction * smaller(c.currentImpulse.x, all(stopImpulse)));
        worst = larger(worst, lawViolationSquared(c, friction, m_system.softness, false));
    }
    return sqrt(largest(worst));
}

// Импульсы и скорости точек после шага тел (в solveVector лежит его ответ) и то, чего закон хочет от точек
// теперь. Ответ — наибольшее расхождение импульсов с этим, м/с.
Real ProximalRound::updatePoints(bool shared) {
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes3 change = relativePointVelocity(p, m_system.solveVector.data());
        c.currentImpulse = c.currentImpulse + c.projected - c.stiffness * projectionDerivativeOf(m_system, i, change);
        c.axisVelocity = c.axisVelocity + change;
        worst = larger(worst, lawViolationSquared(c, p.friction, m_system.softness, shared));
    }
    return sqrt(largest(worst));
}

// Шаг тел решает (M + Jᵀ ρ P J) Δv = Jᵀ (λ + S e − λ₀) − M (v − v₀), где e — расхождение точек с законом, P —
// производная проекции, S = I + (1/ε − 1) P. Без S e правая часть — остаток равновесия: он исправляет ошибку
// прошлого решения, которую жёсткость 1/ε раздувает. S e лежит в projected.
void ProximalRound::newtonStep() {
    const Real softness = m_system.softness;
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_system.solveVector[b] = momentum(m_system.bodies[b], m_startVelocity[b] - m_system.velocity[b]);
    m_system.beginAssembly();
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        m_system.addPatch(i, softness);
        const Lanes3 discrepancy = c.projected - c.currentImpulse;
        c.projected = discrepancy +
                      (1 / (softness * c.takenShare) - 1) * projectionDerivativeOf(m_system, i, discrepancy);
        const Lanes3 impulse = c.currentImpulse - c.startImpulse + c.projected;
        if (any((impulse.x != Lanes{}) | (impulse.y != Lanes{}) | (impulse.z != Lanes{})))
            accumulateImpulses(p, impulse, m_system.solveVector.data());
    }
    m_system.factor();
    m_system.solve();
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_system.velocity[b] = m_system.velocity[b] + m_system.solveVector[b];
}

void ProximalRound::solveByLineSearch(int maxSteps) {
    if (m_hasDiverged) restart(); // разлетелся — от начала круга
    updateImpulses();
    for (; maxSteps > 0 && m_residual > m_tolerance; --maxSteps) {
        lineSearchStep();
        ++newtonSteps;
    }
}

// Импульсы точек по их скоростям: λ = P_K(λ₀ − ρ u). Заодно остаток круга.
void ProximalRound::updateImpulses() {
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.projectionInput = c.startImpulse - c.stiffness * c.axisVelocity;
        c.lawMass = c.stiffness;
        applyCoulombLaw(c, m_system.patches[i].friction, c.currentImpulse);
    }
    m_residual = measureResidual();
}

// Импульсы точек — телам и антиградиент цели. Ответ — наибольшая скорость, которую тело получило бы от
// антиградиента, м/с: это остаток круга.
Real ProximalRound::measureResidual() {
    m_impulseChange.assign(m_system.velocity.size(), Twist{});
    m_antigradient.resize(m_system.velocity.size());
    for (size_t i = 0; i < m_system.patches.size(); ++i)
        accumulateImpulses(m_system.patches[i], m_system.points[i].currentImpulse - m_system.points[i].startImpulse,
                           m_impulseChange.data());
    Real worst = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const ConeBody& body = m_system.bodies[b];
        m_antigradient[b] = m_impulseChange[b] - momentum(body, m_system.velocity[b] - m_startVelocity[b]);
        worst = std::max(worst, dot(m_antigradient[b], velocityFromMomentum(body, m_antigradient[b])) / body.mass);
    }
    return sqrt(worst);
}

// Шаг Ньютона: направление Δv = A⁻¹ g (g — антиградиент), доля шага, где производная цели обращается в ноль,
// и сдвиг на неё. Разложение переживает шаги, пока остаток убывает достаточно быстро.
void ProximalRound::lineSearchStep() {
    if (!m_system.isFactorValid) {
        m_system.beginAssembly();
        for (size_t i = 0; i < m_system.patches.size(); ++i) m_system.addPatch(i, 1);
        m_system.factor();
    }
    const Real slopeAtStart = solveDirection();
    const Real fraction = findFraction(slopeAtStart, slopeAt(1));
    const Real residualBefore = m_residual;
    moveAlong(fraction);
    if (m_residual > kReuseDecrease * residualBefore) m_system.isFactorValid = false;
}

// Направление Δv = A⁻¹ g остаётся в solveVector, ρ J Δv — в axisVelocity точек. Ответ — производная цели в
// начале шага, −Δvᵀ g: она меньше нуля.
Real ProximalRound::solveDirection() {
    m_system.solveVector = m_antigradient;
    m_system.solve();
    Real slopeAtStart = 0;
    m_kineticSlope = 0;
    m_kineticCurvature = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const Twist& change = m_system.solveVector[b];
        const Twist momentumChange = momentum(m_system.bodies[b], change);
        slopeAtStart -= dot(change, m_antigradient[b]);
        m_kineticSlope += dot(momentumChange, m_system.velocity[b] - m_startVelocity[b]);
        m_kineticCurvature += dot(momentumChange, change);
    }
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.axisVelocity = c.stiffness * relativePointVelocity(m_system.patches[i], m_system.solveVector.data());
    }
    return slopeAtStart;
}

// Сдвигает тела на долю fraction направления и пересчитывает импульсы точек и остаток.
void ProximalRound::moveAlong(Real fraction) {
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.projectionInput = c.projectionInput - all(fraction) * c.axisVelocity;
        applyCoulombLaw(c, m_system.patches[i].friction, c.currentImpulse);
    }
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_system.velocity[b] = m_system.velocity[b] + all(fraction) * m_system.solveVector[b];
    m_residual = measureResidual();
}

// Производная цели вдоль направления в доле fraction шага. Она растёт, потому что цель выпукла. Проекция
// точек на этой доле остаётся в projected.
Real ProximalRound::slopeAt(Real fraction) {
    Lanes total{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePoints& c = m_system.points[i];
        c.projected = projectOntoCoulomb(c, c.projectionInput - all(fraction) * c.axisVelocity,
                                         m_system.patches[i].friction);
        total += dot(c.projected - c.startImpulse, c.axisVelocity) / pick(c.stiffness > Lanes{}, c.stiffness, all(1));
    }
    return m_kineticSlope + fraction * m_kineticCurvature - sum(total);
}

// Доля шага, где производная цели обращается в ноль. Полный шаг, если к его концу производная ещё не вышла за
// kFlatSlope начальной. Иначе отрезок [0, 1] делится по секущей, а каждый kBisectEvery-й раз пополам.
Real ProximalRound::findFraction(Real slopeAtStart, Real slopeAtEnd) {
    if (slopeAtEnd <= -kFlatSlope * slopeAtStart) return 1;
    Real low = 0;
    Real high = 1;
    Real slopeAtLow = slopeAtStart;
    Real slopeAtHigh = slopeAtEnd;
    for (int refinement = 0; refinement < kMaxRefinements; ++refinement) {
        Real fraction = (low * slopeAtHigh - high * slopeAtLow) / (slopeAtHigh - slopeAtLow);
        if (refinement % kBisectEvery == kBisectEvery - 1) fraction = (low + high) / 2;
        const Real slope = slopeAt(fraction);
        if (abs(slope) <= -kFlatSlope * slopeAtStart) return fraction;
        if (slope < 0) {
            low = fraction;
            slopeAtLow = slope;
        } else {
            high = fraction;
            slopeAtHigh = slope;
        }
    }
    slopeAt(low); // в projected остаётся проекция на доле low, а не на последней пробной
    return low;
}

// v = v₀ + M⁻¹ Jᵀ (λ − λ₀): общий импульс не теряется. Предел скользящей точки взят до круга; держит она или
// нет, решает опора, которая вышла.
bool ProximalRound::commitSolution(Real share) {
    const Real fraction = m_residual > m_tolerance ? safeFraction() : 1;
    m_impulseChange.assign(m_system.velocity.size(), Twist{});
    bool noneSliding = true;
    bool matchesFactor = m_system.isHoldingOnly;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes3 change = c.currentImpulse - c.startImpulse;
        accumulateImpulses(p, change, m_impulseChange.data());
        p.impulse = all(1 / share) * (c.startImpulse + all(fraction) * change);
        const Lanes zero{};
        const LaneMask holds = holdsAfterRound(c, p.friction, m_tolerance);
        const LaneMask open = c.currentImpulse.x <= zero;
        c.holding = pick(holds, all(1), zero);
        noneSliding = noneSliding && !any(~(holds | open));
        matchesFactor = matchesFactor && !any(c.holding != c.holdingInFactor);
    }
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_system.velocity[b] = m_startVelocity[b] +
                               all(fraction) * velocityFromMomentum(m_system.bodies[b], m_impulseChange[b]);
    m_system.isFactorForHolding = m_system.isFactorValid && matchesFactor;
    return noneSliding;
}

// Оборванный круг берётся долей t найденного изменения импульсов Δλ. Двойственная цель вдоль него
//
//   f(t) = t a + ½ t² c,   a = Δλ · (J v₀ + b),   c = |Jᵀ Δλ|²_M⁻¹ + Σ |Δλ|² / ρ,
//
// (у упругой полосы к b прибавляется c λ₀, а к 1 / ρ — её податливость)
//
// убывает до t = −a / c, а λ остаётся в конусе, поэтому энергии такой шаг не добавит.
Real ProximalRound::safeFraction() const {
    Lanes decrease{}, softPart{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePoints& c = m_system.points[i];
        const Lanes3 change = c.currentImpulse - c.startImpulse;
        decrease -= dot(change, relativePointVelocity(m_system.patches[i], m_startVelocity.data()) + c.bias);
        decrease -= change.x * c.compliance * c.startImpulse.x;
        softPart += change.x * c.compliance * change.x;
        softPart += dot(change, change) / pick(c.stiffness > Lanes{}, c.stiffness, all(1));
    }
    Real curvature = sum(softPart);
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        curvature += dot(m_impulseChange[b], velocityFromMomentum(m_system.bodies[b], m_impulseChange[b]));
    return curvature > sum(decrease) ? std::max(Real(0), sum(decrease) / curvature) : 1;
}

} // namespace kp
