// Один толчок острова. Три способа решить его, от дешёвого к дорогому, описаны в ConeSolver.hpp; накат лежит в
// ConeCoast, подстановка — в HoldSubstitution, круги — в ConeRounds. Здесь: подготовка острова, последний толчок в
// половину прошлого и выталкивание. Прежде чем решать, толчок получает от ConeKick тёплый старт и свободный полёт.

#include "ConeSolver.hpp"
#include "ConeMath.hpp"
#include "math/Tolerances.hpp"
#include "JointArcs.hpp"

namespace kp {

namespace {

using Twist = ConeSolver::Twist;

// Решений одного толчка, пока дуги сочленений не установятся: на плечах начала подшага и на плечах середины.
constexpr int kMostArcSolves = 5;
constexpr int kMostMiddleSolves = 12;
constexpr Real kSettledArc = Real(1e-5); // м/с: дуги с такой ошибкой установились
constexpr Real kSlowestArc = Real(0.8);  // доля ошибки прошлого решения: медленнее — ответа, скорее всего, нет

// Какие точки держат, угадывается до первого решения. У касания, которое уже давило, держат давившие точки,
// у нового — те, что не расходятся: в падающем столбике кубы стоят друг на друге, и опорой станут все.
void guessHolding(ConeSystem& system, const ConeKick& kick) {
    for (size_t b = 0; b < system.bodies.size(); ++b)
        system.velocity[b] = freeFlightVelocity(system.bodies[b], kick.share);

    for (size_t i = 0; i < system.patches.size(); ++i) {
        const ConePatch& patch = system.patches[i];
        ConePoints& points = system.points[i];
        const Lanes zero{};
        const LaneMask isFresh = (patch.fresh > zero) & (points.live > zero);
        Lanes closing = -patch.impulse.x; // меньше нуля — точка давит или сходится
        if (any(isFresh)) {
            const Lanes normalSpeed = relativePointVelocity(patch, system.velocity.data()).x +
                                      biasVelocity(patch, points, system.substep).x;
            closing = pick(isFresh, normalSpeed - all(kTouchTolerance * kick.forceSpeed), closing);
        }
        points.holding = pick(((closing < zero) & (points.live > zero)) | points.isLocked, all(1), zero);
    }
}

// Соскальзывает ли давившая точка: она движется, а трения по прошлому импульсу не хватит, чтобы её остановить.
// Рывок кубика под тонной — ещё не скольжение.
bool hasSlidingPressedPoint(ConeSystem& system, Real share, Real forceSpeed) {
    const Real slowSpeed = kSlideShare * forceSpeed;
    for (size_t b = 0; b < system.bodies.size(); ++b) system.solveVector[b] = system.bodies[b].velocity;
    system.solveVector.back() = {};

    for (size_t i = 0; i < system.patches.size(); ++i) {
        const ConePatch& patch = system.patches[i];
        const ConePoints& points = system.points[i];
        const Lanes zero{};
        const Lanes3 u = relativePointVelocity(patch, system.solveVector.data()) + patch.drivenVelocity;
        const Lanes ownMass = points.massShare * points.effectiveMass;
        const Lanes wantedY = share * patch.impulse.y - ownMass * u.y;
        const Lanes wantedZ = share * patch.impulse.z - ownMass * u.z;
        const Lanes maxFriction = (share * patch.friction) * patch.impulse.x;
        const LaneMask isPressed = (patch.impulse.x > zero) & ~points.isLocked;
        const LaneMask isMoving = u.y * u.y + u.z * u.z > all(slowSpeed * slowSpeed);
        const LaneMask isNotStopped = wantedY * wantedY + wantedZ * wantedZ > maxFriction * maxFriction;
        if (any(isPressed & isMoving & isNotStopped)) return true;
    }
    return false;
}

// Насколько закон Кулона нарушен, если взять половину прошлых импульсов, м²/с²; у открытых точек нарушения
// нет.
Real halfKickViolationSquared(ConeSystem& system, Real share) {
    Lanes worst{};
    for (size_t i = 0; i < system.patches.size(); ++i) {
        const ConePatch& patch = system.patches[i];
        ConePoints& points = system.points[i];
        const Lanes3 half = all(share) * patch.impulse;
        points.coneFriction = Lanes{};
        points.cylinderLimit = patch.friction * half.x;
        Lanes3 velocity = relativePointVelocity(patch, system.velocity.data()) + patch.drivenVelocity;
        if (patch.isLine) velocity.x += patch.springVelocity;
        if (patch.isLine) setLineBounds(patch, points, velocity.x, share, false);
        const Lanes3 wanted = half - points.effectiveMass * velocity;
        const Lanes3 wrong = projectOntoCoulomb(points, wanted, patch.friction) - half;
        const Lanes squared = dot(wrong, wrong) * points.inverseEffectiveMass * points.inverseEffectiveMass;
        worst = larger(worst, pick((half.x > Lanes{}) | points.isLocked, squared, Lanes{}));
    }
    return largest(worst);
}

// Скорость конца кадра не тормозит упругие точки, которым до встречи ещё лететь: их удар — дело следующего кадра
// (impacts/ImpactSequence), и налететь тела должны с полной скоростью.
void releaseBounces(ConeSystem& system) {
    constexpr Real kFar = Real(1e3); // м
    // Намного меньше kTogether: предсказание удара и решатель расходятся на сотые доли миллиметра, и встреча не должна
    // выпасть между ними.
    constexpr Real kFlyingGap = kTogether / 10;
    for (ConePatch& patch : system.patches) {
        const LaneMask isFlying = (patch.isElastic > Lanes{}) & (patch.separation > all(kFlyingGap));
        patch.separation = pick(isFlying, all(kFar), patch.separation);
    }
}

} // namespace

void ConeSolver::clear() {
    m_frameVelocity.clear();
    m_system.clear();
    m_kick.startFrame();
    m_coast.clear();
    m_rounds.startFrame();
    m_substitution.startFrame();
}

void ConeSolver::build(Real substep, bool isLooped) {
    m_system.isLooped = isLooped;
    m_system.build(substep);
    m_kick.contactGain.assign(m_system.velocity.size(), Twist{});
    m_kick.summedVelocity.assign(m_system.velocity.size(), Twist{});
    m_kick.measureForceSpeed(m_system);
    m_kick.slack = 0;
    m_kick.isWarm = false;

    guessHolding(m_system, m_kick);
    m_kick.isCalm = !hasSlidingPressedPoint(m_system, m_kick.share, m_kick.forceSpeed);
    updateDeepest();
    m_kick.maxPointTravel = substep * m_system.pointSpeedBound(m_system.velocity);
}

void ConeSolver::patchesRefreshed(bool arms) {
    if (arms) m_system.isFactorForHolding = m_kick.isWarm = false;
    updateDeepest();
}

ConeSolver::Twist ConeSolver::displacement(size_t body) const {
    return all(m_system.substep) * m_kick.summedVelocity[body];
}

void ConeSolver::updateDeepest() {
    Lanes deepest{};
    for (const ConePatch& patch : m_system.patches) deepest = smaller(deepest, patch.separation);
    m_deepest = least(deepest);
}

// Толчок решается самым дешёвым из подходящих способов. Если точки не скользят, сначала предсказывается,
// какие из них сойдутся, и пробуется подстановка; не вышло — круги.
void ConeSolver::solve(Real share, bool bodiesMove, int maxSteps) {
    m_coast.applyToPatches();
    m_kick.share = share;
    m_kick.bodiesMove = bodiesMove;
    m_startsFrame = bodiesMove && share < 1;
    if (!bodiesMove) releaseBounces(m_system);
    if (m_system.patches.empty()) {
        fly();
        return;
    }

    if (m_system.hasJoints && bodiesMove) {
        solveWithArcs(maxSteps);
        return;
    }
    if (m_system.hasJoints) rememberStart();
    solveKick(maxSteps);
    if (m_system.hasJoints) m_outsideWork += outsideWork();
}

// Дуга, по которой плечи сочленений поворачиваются за подшаг, зависит от скоростей, которые ещё не найдены. Толчок
// поэтому решается снова от того же начала, пока дуги не перестанут меняться; импульсы остаются от прошлого раза.
// Дуги не сошлись — импульсы прикладываются к плечам середины подшага.
void ConeSolver::solveWithArcs(int maxSteps) {
    rememberStart();
    if (!settleArcs(maxSteps, kMostArcSolves)) solveOnMiddleArms(maxSteps);
    m_outsideWork += outsideWork();
}

void ConeSolver::rememberFrameStart() {
    if (!m_frameVelocity.empty()) return;
    for (const ConeBody& body : m_system.bodies) m_frameVelocity.push_back(body.velocity);
    m_frameVelocity.push_back(Twist{});
}

void ConeSolver::rememberStart() {
    rememberFrameStart();
    m_startVelocity.resize(m_system.bodies.size() + 1);
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_startVelocity[b] = m_system.bodies[b].velocity;
    m_startVelocity.back() = {}; // тело без массы
    m_startSeparation.resize(m_system.patches.size());
    for (size_t i = 0; i < m_system.patches.size(); ++i) m_startSeparation[i] = m_system.patches[i].separation;
}

void ConeSolver::returnToStart() {
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.bodies[b].velocity = m_startVelocity[b];
    for (size_t i = 0; i < m_system.patches.size(); ++i) m_system.patches[i].separation = m_startSeparation[i];
}

// Ответ «нет» — за mostSolves решений дуги не установились или почти перестали сходиться.
bool ConeSolver::settleArcs(int maxSteps, int mostSolves) {
    m_kick.restartArcs();
    Real previous = 0;
    for (int solves = 1;; ++solves) {
        solveKick(maxSteps);
        const Real error = m_kick.jointArcError(m_system);
        if (error <= kSettledArc) return true;
        if (solves == mostSolves || (solves > 2 && error > kSlowestArc * previous)) return false;
        previous = error;
        m_kick.improveArcs(m_system);
        returnToStart();
    }
}

// Целый толчок сначала делится на две половины, как на границе кадра: первая заканчивает прошлый подшаг и приложена к
// плечам его конца. Иначе плечи середины сдвинули бы на полподшага вперёд и её. Плечи берутся сперва по прежним
// скоростям, потом по найденным; на время решения натянутые звенья получают жёсткость (stiffenByTension).
void ConeSolver::solveOnMiddleArms(int maxSteps) {
    constexpr int kMostPlacements = 4;
    constexpr int kSolvesPerPlacement = 3;
    returnToStart();
    if (m_kick.share == 1) {
        m_kick.share = Real(0.5);
        m_kick.bodiesMove = false;
        solveKick(maxSteps);
        m_outsideWork += outsideWork();
        m_kick.bodiesMove = true;
        for (size_t b = 0; b < m_system.bodies.size(); ++b) m_startVelocity[b] = m_system.bodies[b].velocity;
    }
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = m_startVelocity[b];
    const StepArray<ConeBody> bodies = m_system.bodies;
    const StepArray<Twist> start = m_startVelocity;
    for (int placement = 1; placement <= kMostPlacements; ++placement) {
        m_system.bodies = bodies;
        m_startVelocity = start;
        moveArmsToMiddle(m_system);
        stiffenByTension(m_system, m_kick.share, m_startVelocity);
        returnToStart();
        armsMoved();
        settleArcs(maxSteps, placement < kMostPlacements ? kSolvesPerPlacement : kMostMiddleSolves);
    }
    m_startVelocity = start;
    for (size_t b = 0; b < bodies.size(); ++b) {
        const Twist found = m_system.bodies[b].velocity;
        m_system.bodies[b] = bodies[b];
        m_system.bodies[b].velocity = found;
    }
    returnArmsToStart(m_system);
    armsMoved();
}

void ConeSolver::armsMoved() { m_system.isFactorForHolding = m_kick.isWarm = false; }

// Ось наклона поворачивается вместе с телами: скорость, которая прошлому толчку шла вдоль края конуса, новому уже
// направлена поперёк. Наибольшая такая прибавка за подшаг — h ω² на плече пары, м/с; это не удар.
Lanes ConeSolver::turnOfTilt(const ConePatch& patch) const {
    const Twist& a = m_startVelocity[size_t(patch.a)];
    const Twist& b = m_startVelocity[size_t(patch.b)];
    const Real turning = sqrt(sum(a.angular * a.angular)) + sqrt(sum(b.angular * b.angular));
    const LaneMask isTilt = dot(patch.tiltAxisA, patch.tiltAxisA) > Lanes{};
    const Lanes arm = root(dot(patch.turningArm, patch.turningArm));
    return pick(isTilt, all(m_system.substep * turning * turning) * arm, Lanes{});
}

// Энергия, которую телам за толчок дали касания, упоры и сопротивление среды, Дж: импульс λ меняет её на
// λ · J (v₀ + v₁) / 2. Сочленение работы не совершает, но если кадр начат со скоростью, которой оно не допускает (тело
// ударили или дёрнули), гасит её, и энергия λ · J v₀ / 2 теряется по-настоящему.
Real ConeSolver::outsideWork() const {
    StepArray<Twist> twiceMean(m_system.velocity.size(), Twist{});
    Real drag = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const ConeBody& body = m_system.bodies[b];
        const Twist& start = m_startVelocity[b];
        twiceMean[b] = start + body.velocity;
        const Twist slowed{(dampingOverShare(body.damp.linear, m_kick.share) - 1) * start.linear,
                           (dampingOverShare(body.damp.angular, m_kick.share) - 1) * start.angular};
        drag += dot(momentum(body, slowed), twiceMean[b]);
    }
    Lanes work{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& patch = m_system.patches[i];
        const LaneMask isLocked = patch.isLine ? patch.isPlaced > Lanes{} : m_system.points[i].isLocked;
        Lanes3 whole = workingVelocity(patch, twiceMean.data()) + all(2) * patch.drivenVelocity;
        if (patch.isLine) whole.x = withoutTurn(whole.x, 2 * turnOfTilt(patch));
        const Lanes3 jerk =
            m_startsFrame ? relativePointVelocity(patch, m_frameVelocity.data()) + patch.drivenVelocity : Lanes3{};
        work += m_system.points[i].live * dot(patch.impulse, pick(isLocked, jerk, whole));
    }
    return (m_kick.share * sum(work) + drag) / 2;
}

// Импульс пружины за толчок в долю s подшага h берётся по растяжению x + ¼ h² a, где a — его ускорение:
//
//   λ = −s h k x − ¼ h² k (u₁ − u₀) − s h d u₁,   u₀ и u₁ — скорости растяжения до и после толчка.
//
// Это правило середины (Newmark 1959, β = ¼): оно устойчиво при любой жёсткости k и энергии колебаний не теряет. Решатель
// видит его как J v + b + c λ = 0.
void ConeSolver::loadSprings() {
    if (!m_system.hasSprings) return;
    const Real h = m_system.substep;
    const Real share = m_kick.share;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& patch = m_system.patches[i];
        const Lanes inertial = (h * h / 4) * patch.elasticity;
        const Lanes whole = inertial + (share * h) * patch.viscosity;
        const LaneMask isElastic = whole > Lanes{};
        if (!any(isElastic)) continue;

        const Lanes compliance = pick(isElastic, all(1) / pick(isElastic, whole, all(1)), Lanes{});
        const Lanes startSpeed = workingVelocity(patch, m_startVelocity.data()).x;
        const Lanes pull = (share * h) * patch.elasticity * patch.stretch;
        m_system.points[i].compliance = compliance;
        patch.springVelocity = compliance * (pull - inertial * startSpeed);
    }
}

void ConeSolver::solveKick(int maxSteps) {
    loadSprings();
    if (!m_kick.isWarm) m_kick.warmStart(m_system);
    m_kick.shrinkWarmStart(m_system);
    m_kick.measureContactSpeed();
    m_kick.startVelocities(m_system);
    m_kick.turnArms(m_system, m_kick.bodiesMove);
    // Подстановка знает лишь точки, которые держат или открыты; привод и предел хода, у которых границы свои, решают
    // круги.
    const bool mayHold = m_kick.isCalm && !m_system.hasLines;
    if (mayHold) m_landing.predictHolding(m_kick.share, m_kick.forceSpeed);

    m_kick.hasHoldAnswer = mayHold;
    if (mayHold && m_substitution.hold()) {
        m_deepest = m_substitution.deepest();
        return;
    }

    m_rounds.solve(maxSteps);
    updateDeepest();
}

// Нет касаний: тела летят.
void ConeSolver::fly() {
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const Twist velocity = freeFlightVelocity(m_system.bodies[b], m_kick.share);
        m_system.bodies[b].velocity = velocity;
        m_system.velocity[b] = velocity;
    }
    m_kick.maxPointTravel = m_system.substep * m_system.pointSpeedBound(m_system.velocity);
}

// Открытые точки не проверяются: те, что после такого толчка сойдутся, решит первый толчок следующего кадра.
bool ConeSolver::tryHalfPreviousKick() {
    m_startsFrame = false;
    m_kick.share = Real(0.5);
    if (m_system.patches.empty()) {
        fly();
        return true;
    }

    if (m_system.hasJoints) rememberStart();
    loadSprings();
    if (!m_kick.isWarm) m_kick.warmStart(m_system);
    m_kick.startVelocities(m_system);
    const Real slowSpeed = kSlideShare * m_kick.forceSpeed;
    if (!(halfKickViolationSquared(m_system, m_kick.share) <= slowSpeed * slowSpeed)) return false;

    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.bodies[b].velocity = m_system.velocity[b];
    m_kick.maxPointTravel = m_system.substep * m_system.pointSpeedBound(m_system.velocity);
    if (m_system.hasJoints) m_outsideWork += outsideWork();
    return true;
}

// Скорости сдвига ложатся в summedVelocity, откуда displacement берёт сдвиг тел.
bool ConeSolver::pushOut(const PushOutRule& rule, int maxSteps) {
    constexpr Real kDeepEnough = Real(1.1); // долей rule.depth: ради меньшей глубины решать нечего
    if (!(m_deepest < -(kDeepEnough * rule.depth))) return false;

    m_rounds.pushOut(rule.depth, rule.maxShift, maxSteps);
    m_kick.maxPointTravel += m_system.substep * m_system.pointSpeedBound(m_system.velocity);
    m_kick.slack = 0;
    for (size_t b = 0; b < m_kick.summedVelocity.size(); ++b) m_kick.summedVelocity[b] = m_system.velocity[b];
    return true;
}

// Если прибавки по нынешним импульсам и плечам ещё нет, площадки сначала получают накопленный накат, затем
// прибавка считается.
const StepArray<ConeSolver::Twist>& ConeSolver::contactGain() {
    if (!m_kick.isWarm) {
        m_coast.applyToPatches();
        m_kick.warmStart(m_system);
    }
    return m_kick.contactGain;
}

} // namespace kp
