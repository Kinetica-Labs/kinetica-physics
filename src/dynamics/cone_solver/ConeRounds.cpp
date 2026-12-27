// Ход решения кругами. solve читается как оглавление: взгляд на точки, покой это или удар, затем тело на
// опоре решается сразу, а остальное — кругами, пока ответ не станет законом Кулона, и ответ записывается
// телам.

#include "ConeRounds.hpp"
#include "ConeMath.hpp"

#include <algorithm>

namespace kp {

namespace {

// Нарушение закона Кулона не больше стольких скоростей от внешних сил за подшаг — это покой, а не удар.
constexpr Real kQuietViolationRatio = 4;
// Скользящая точка нарушает закон меньше этой доли скорости от импульсов — круг последний.
constexpr Real kSlidingShare = Real(0.05);
// Податливость рельсов: запертая полоса с импульсом λ уступает со скоростью kRailCompliance · λ / m. Силы внутри
// избыточной связки (предмет между двумя пальцами) движением не определены, и без податливости росли бы с каждым кругом
// до срыва касаний. В остальных кусках её нет: она отнимает энергию.
constexpr Real kRailCompliance = Real(4e-6);
// Доля скорости точек друг относительно друга: в движущемся острове держащим точкам можно ползти настолько.
constexpr Real kCreepShare = Real(0.003);
// Доля скорости от импульсов и внешних сил за подшаг: удар решён с этой точностью.
constexpr Real kImpactShare = Real(0.1);
// Во столько раз за круг твердеет остров, у которого жёсткий круг не сошёлся, — не быстрее.
constexpr Real kHardeningRate = 30;
// Кругов не больше стольких у острова, который движется: остальное доберёт следующий толчок. У стоящего
// острова их может быть больше.
constexpr int kMovingRounds = 6;
constexpr Real kRailStillShare = Real(1e-5); // доля скорости от импульсов: рельс, ползущий медленнее, стоит
constexpr int kRestingRounds = 10;

// Прибавка n, от которой телу ни силы, ни момента: Σ n = 0, Σ n y = 0, Σ n z = 0. Её числа — площади
// треугольников из остальных трёх точек, знаки чередуются.
Lanes balancedPressure(const ConePatch& patch) {
    const Lanes3 at = toAxes(patch, patch.armA);
    const auto area = [&](int i, int j, int k) {
        return (at.y[j] - at.y[i]) * (at.z[k] - at.z[i]) - (at.z[j] - at.z[i]) * (at.y[k] - at.y[i]);
    };
    return Lanes{area(1, 2, 3), -area(0, 2, 3), area(0, 1, 3), -area(0, 1, 2)};
}

bool hasOneNormal(const ConePatch& patch) {
    const Lanes3& normal = patch.axes[0];
    return !any((normal.x != all(normal.x[0])) | (normal.y != all(normal.y[0])) | (normal.z != all(normal.z[0])));
}

// Давление под жёсткой площадкой из четырёх точек законами движения не определено: прибавка (+ − + −) по углам
// не даёт телу ни силы, ни момента. Но трение каждой точки зависит от её давления, и у скользящего с вращением
// тела эта прибавка меняет путь. Из всех раскладок верна самая ровная — та, где такой прибавки нет.
//
// Здесь прибавка убирается из нормальных импульсов — всю или столько, чтобы ни одна точка не потянула тело к опоре.
void evenPressure(ConePatch& patch) {
    if (patch.pointCount < 4 || !hasOneNormal(patch)) return;
    const Lanes balanced = balancedPressure(patch);
    const Real squaredLength = sum(balanced * balanced);
    if (!(squaredLength > 0)) return;

    Lanes& pressure = patch.impulse.x;
    const Lanes excess = all(sum(balanced * pressure) / squaredLength) * balanced;
    Real share = 1;
    for (int k = 0; k < 4; ++k)
        if (excess[k] > pressure[k]) share = std::min(share, std::max(pressure[k], Real(0)) / excess[k]);
    pressure -= all(share) * excess;
}

} // namespace

void ConeRounds::solve(int maxSteps) {
    m_round.newtonSteps = 0;
    m_startVelocity = m_system.velocity;
    Violation off = lookAtPoints();
    judgeKick(off);
    if (!m_isQuiet && m_kick.isTurning) {
        m_kick.turnArms(m_system, false);
        off = lookAtPoints();
    }
    if (m_system.bodies.size() > 1 || m_system.hasJoints || !solveSingleBody()) runRounds(off, maxSteps);
    commit();
}

// Первый взгляд на точки: какие скользят и насколько они нарушают закон.
ConeRounds::Violation ConeRounds::lookAtPoints() {
    markSlidingPoints();
    return measureViolation();
}

// Скользят точки, которые до толчка двигались быстрее kSlideShare: это видно по телам, а не по силам. Предел
// трения скользящих — μ на опору, предсказанную скоростями начала круга; внутри круга он не меняется. Здесь
// же ставится слагаемое b, которое от скоростей тел не зависит, а давление скользящих площадок ровняется.
void ConeRounds::markSlidingPoints() {
    const Real slowSpeed = kSlideShare * (m_kick.contactSpeed + m_kick.forceSpeed);
    m_previousVelocity.resize(m_system.velocity.size());
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_previousVelocity[b] = m_system.bodies[b].velocity;
    m_previousVelocity.back() = {};

    for (auto [patch, points] : m_system.eachPatch()) {
        const Lanes3 before = relativePointVelocity(patch, m_previousVelocity.data()) + patch.drivenVelocity;
        const LaneMask isFast = tangentSquared(before) > all(slowSpeed * slowSpeed);
        points.wasSliding = pick(isFast & ~points.isLocked, points.live, Lanes{});
        if (any(points.wasSliding > Lanes{})) evenPressure(patch);
        points.bias = biasVelocity(patch, points, m_system.substep);
    }
}

// Нарушение |P(λ₀ − m (J v₀ + b)) − λ₀| / m, где m — масса точки: у держащей точки это скорость, у точки,
// которая давит, хотя тела разошлись, — скорость от её импульса. У нескользящих точек конус не сдвинут на
// μ |uₜ| (de Saxcé, Feng 1998): без сдвига ответ v = 0 находится всегда, когда равновесие есть (Моро), а
// сдвиг по ползущей скорости сам сталкивал бы постройку в скольжение. Заодно ставится начало круга: у каждой
// точки импульс λ₀ и скорость J v + b.
ConeRounds::Violation ConeRounds::measureViolation() {
    Lanes holdingSquared{}, slidingSquared{}, relativeSquared{}, support{};
    for (auto [patch, points] : m_system.eachPatch()) {
        const Lanes zero{};
        const Lanes3 u = relativePointVelocity(patch, m_system.velocity.data());
        points.startImpulse = points.currentImpulse = all(m_kick.share) * patch.impulse;
        if (patch.isLine) points.bias = biasVelocity(patch, points, m_system.substep);
        if (patch.isLine && m_system.isLooped)
            points.bias.x += kRailCompliance * patch.isPlaced * points.inverseEffectiveMass * points.startImpulse.x;
        points.axisVelocity = u + points.bias;
        relativeSquared = larger(relativeSquared,
                                 points.live * dot(u + patch.drivenVelocity, u + patch.drivenVelocity));
        support = larger(support, points.startImpulse.x * points.inverseEffectiveMass);

        const LaneMask slides = points.wasSliding > zero;
        points.coneFriction = pick(slides, zero, patch.friction);
        points.cylinderLimit = patch.friction * larger(points.startImpulse.x - points.massShare * points.effectiveMass *
                                                                                   points.axisVelocity.x,
                                                       zero);
        if (patch.isLine) setLineBounds(patch, points, u.x + patch.drivenVelocity.x, m_kick.share, m_kick.bodiesMove);
        const Lanes wrong = lawViolationSquared(points, patch.friction, 0, false);
        holdingSquared = larger(holdingSquared, pick(slides, zero, wrong));
        slidingSquared = larger(slidingSquared, pick(slides, wrong, zero));
    }
    return {sqrt(largest(holdingSquared)), sqrt(largest(slidingSquared)), sqrt(largest(relativeSquared)),
            largest(support)};
}

// Покой это или удар и с чего начать. В ударе прошлые импульсы ни при чём, и первый круг начинается с ответа
// hold, пусть точки ему и не подчинились. В покое он начинается с того, что ближе к закону: обычно прошлые
// импульсы верны почти точно. Скорость от импульсов contactSpeed при этом не меньше нарушения.
void ConeRounds::judgeKick(const Violation& off) {
    const Real wrong = std::max(off.holding, off.sliding);
    const Real forceSpeed = m_kick.forceSpeed;
    m_warmSpeed = m_kick.contactSpeed;
    m_kick.contactSpeed = std::max(m_kick.contactSpeed, wrong);
    m_isQuiet = !m_hasStruck && wrong <= kQuietViolationRatio * forceSpeed &&
                off.relativeSpeed <= kImpactSpeedRatio * forceSpeed;
    m_hasStruck |= !m_isQuiet;
    m_kick.hasHoldAnswer = m_kick.hasHoldAnswer && (!m_isQuiet || m_round.holdingAnswerIsCloser(wrong));
}

// Тело на неподвижной опоре решается сразу одной задачей; не сошлось — кругами, от того же начала.
bool ConeRounds::solveSingleBody() {
    if (m_kick.hasHoldAnswer) {
        for (ConePoints& points : m_system.points) {
            points.currentImpulse = points.holdingImpulse;
            points.axisVelocity = points.holdingVelocity;
        }
        m_system.velocity[0] = m_system.solveVector[0];
    }
    if (!m_singleBody.solve(m_startVelocity[0], m_kick.standingSpeed())) {
        m_system.velocity[0] = m_startVelocity[0];
        measureViolation(); // ставит начало круга заново
        return false;
    }
    m_kick.isCalm = m_singleBody.commitSolution(m_startVelocity[0], m_kick.share);
    m_kick.hasHoldAnswer = false;
    return true;
}

// Круги идут, пока ответ не станет законом Кулона или не кончатся шаги. В покое последний круг — жёсткий,
// решённый до малого остатка, и скользящих точек нет.
void ConeRounds::runRounds(Violation off, int maxSteps) {
    for (int round = 1;; ++round) {
        solveRound(off, maxSteps);
        const bool isSoftOrRough = m_system.softness > kRestSoftness ||
                                   m_round.residual() > kStillShare * m_kick.contactSpeed;
        // У привода с тяжёлым грузом на лёгком звене один круг недодаёт силы, хотя остаток мал.
        const bool isEnough = m_isQuiet && m_kick.isCalm && !isSoftOrRough && !m_system.hasMotors;
        if (isEnough || m_round.newtonSteps >= maxSteps) break;
        off = measureViolation();
        if (isConverged(off, round)) break;
    }
}

void ConeRounds::solveRound(const Violation& off, int maxSteps) {
    m_system.setSoftness(chooseSoftness(off));
    m_round.setTolerance(std::max(off.holding, off.sliding), m_kick.contactSpeed + m_kick.forceSpeed, m_isQuiet);
    m_round.saveStartVelocities();
    bool isSolved = m_round.solvePrimalDual(maxSteps - m_round.newtonSteps, m_kick.hasHoldAnswer);
    m_kick.hasHoldAnswer = false;
    if (!isSolved && m_system.softness < kImpactSoftness && m_round.newtonSteps < maxSteps) {
        m_isCareful = true;
        m_system.setSoftness(kImpactSoftness);
        m_round.restart();
        isSolved = m_round.solvePrimalDual(maxSteps - m_round.newtonSteps, false);
    }
    if (!isSolved) m_round.solveByLineSearch(maxSteps - m_round.newtonSteps);
    m_lastSoftness = m_system.softness;
    m_kick.isCalm = m_round.commitSolution(m_kick.share);
}

// Податливость ε сдвигает точку с опорой λ со скоростью ε λ / m. Эта скорость не должна превышать нынешнего
// нарушения: иначе под тонной и в распоре арки круги не сходятся. Ответ hold точен, поэтому круг от него идёт
// с податливостью покоя. Так же решаются и сочленения-дерево: у их точных требований ответ один при любых импульсах,
// а мягкий круг подтягивал бы лёгкое звено под тяжёлым грузом на сотую долю нарушения.
Real ConeRounds::chooseSoftness(const Violation& off) const {
    // Жёсткий круг в этом кадре уже разлетался — от ответа hold он разлетится и теперь: круг сразу берётся мягче.
    const bool startsHard = m_kick.hasHoldAnswer && !m_isCareful;
    if (startsHard || (m_system.hasLines && !m_system.isLooped)) return kRestSoftness;

    const Real wrong = std::max(off.holding, off.sliding);
    const Real stiffest = m_system.hasSoftRails() ? kRailCompliance : kRestSoftness;
    const Real softness = std::max(stiffest,
                                   std::min(kImpactSoftness, wrong / std::max(m_kick.contactSpeed, off.supportSpeed)));
    return m_isCareful ? std::max(softness, m_lastSoftness / kHardeningRate) : softness;
}

// Нужен ли ещё круг от найденного ответа. Держащая точка не должна ползти: её скорость копится, и круги идут,
// пока она больше kStillShare, а в движущемся острове — kCreepShare. Скользящей хватает kSlidingShare, а
// удару — kImpactShare: остальное добирает следующий толчок. Держащим точкам и удар поблажки не даёт: доля
// его скорости — это глубина, которую потом возвращает выталкивание, и кубик под тонной, который дёргают
// каждый кадр, выползал бы.
bool ConeRounds::isConverged(const Violation& off, int round) const {
    // Сочленения-дерево решаются точно: ползущий рельс под грузом работал бы как тормоз.
    if (m_system.hasLines && !m_system.isLooped)
        return round >= kRestingRounds || (off.holding <= kRailStillShare * m_kick.contactSpeed &&
                                           off.sliding <= kSlidingShare * m_kick.contactSpeed);

    const Real still = kStillShare * m_kick.contactSpeed;
    const Real creep = kCreepShare * off.relativeSpeed;
    const bool isResting = m_isQuiet && creep < still;
    if (round >= (isResting ? kRestingRounds : kMovingRounds)) return true;

    if (m_isQuiet) return off.holding <= std::max(still, creep) && off.sliding <= kSlidingShare * m_kick.contactSpeed;
    return off.holding <= m_kick.standingSpeed() && off.sliding <= kImpactShare * (m_warmSpeed + m_kick.forceSpeed);
}

// Ответ кругов — телам: их скорости, прибавка скорости от импульсов и зазоры точек. Импульсы уже в площадках.
void ConeRounds::commit() {
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        m_kick.contactGain[b] = m_kick.contactGain[b] +
                                all(1 / m_kick.share) * (m_system.velocity[b] - m_startVelocity[b]);
        m_system.bodies[b].velocity = m_system.velocity[b];
    }
    for (size_t i = 0; m_kick.bodiesMove && i < m_system.patches.size(); ++i) {
        ConePatch& patch = m_system.patches[i];
        const ConePoints& points = m_system.points[i];
        patch.separation +=
            points.live * m_system.substep *
            (relativePointVelocity(patch, m_system.velocity.data()) + patch.drivenVelocity + patch.arcVelocity).x;
    }
    m_kick.slack = 0;
    m_kick.maxPointTravel = m_system.pointTravelBound(m_system.velocity);
}

// Выталкивание: после последнего толчка кадра тела, вошедшие друг в друга глубже допустимого, расходятся сдвигом поз.
// Скоростей тел и импульсов касаний оно не меняет, но обнуляет трение площадок: после него остров не решается.
//
// Скорости сдвига наименьшей энергии ½ |v|²_M, при которых глубокие точки доходят до поверхности. Трения
// здесь нет: сдвиг исправляет позы, а не движение, и трение на стенках клина не дало бы телам разойтись.
// Точки решаются вместе, а не по одной: сдвинутое тело входит в соседние, и куча качается без конца. Прочим
// точкам разрешено лишь не входить глубже, а не стоять на месте: иначе малая глубина уводит звено цепи далеко.
void ConeRounds::pushOut(Real depth, Real maxShift, int maxSteps) {
    std::fill(m_system.velocity.begin(), m_system.velocity.end(), ConeSystem::Twist{});
    m_system.setSoftness(kImpactSoftness);

    // Каждой точке задаётся скорость, при которой она за подшаг поднимется на свою глубину сверх допустимой.
    Lanes fastest{};
    for (auto [patch, points] : m_system.eachPatch()) {
        patch.friction = Lanes{}; // насовсем: после выталкивания площадки не решаются
        points.coneFriction = points.cylinderLimit = Lanes{};
        points.startImpulse = points.bias = Lanes3{};
        if (patch.isLine) { // сдвиг поз держат только запертые направления
            points.lowest = pick(patch.isPlaced > Lanes{}, patch.lowest, Lanes{});
            points.highest = pick(patch.isPlaced > Lanes{}, patch.highest, Lanes{});
        }

        const Lanes excess = points.live * larger(-patch.separation - depth, Lanes{});
        // Один множитель на все точки площадки: наклон тела остаётся прежним.
        const Real largestExcess = largest(excess);
        const Real limit = largestExcess > maxShift ? maxShift / largestExcess : Real(1);
        points.bias.x = points.live *
                        (allowedApproachSpeed(patch, points, m_system.substep) - excess * (limit / m_system.substep));
        fastest = larger(fastest, -points.bias.x);
    }

    const Real allowed = std::max(depth / m_system.substep, kImpactShare * largest(fastest));
    solvePushOut(largest(fastest), allowed, m_round.newtonSteps + maxSteps);

    m_system.isFactorValid = m_system.isFactorForHolding = false;
    m_system.velocity.back() = {};
}

// Круги выталкивания, м/с: fastest — с какой скоростью должна подняться самая глубокая точка, allowed — с какой
// любой точке ещё можно уступить.
//
// Мягкий круг ошибается: точка с импульсом λ уступает со скоростью ε λ / m. Чтобы поднять тяжёлое тело, лёгкому
// под ним нужен большой импульс, и оно само уходит в пол: при массах 200:1 и ε = 0,01 — на две поднятые
// глубины. Поэтому, пока точки уступают больше allowed, решается ещё один круг — с такой податливостью, при
// которой самая нагруженная точка уступит ровно столько.
void ConeRounds::solvePushOut(Real fastest, Real allowed, int stepLimit) {
    Real violation = fastest;
    for (int round = 1;; ++round) {
        m_round.setTolerance(violation, m_kick.contactSpeed + m_kick.forceSpeed, false);
        m_round.saveStartVelocities();
        m_round.restart();
        if (!m_round.solvePrimalDual(stepLimit - m_round.newtonSteps, false))
            m_round.solveByLineSearch(stepLimit - m_round.newtonSteps);
        if (round == kMovingRounds || m_round.newtonSteps >= stepLimit) return;

        Lanes wrong{}, support{};
        for (auto [patch, points] : m_system.eachPatch()) {
            points.startImpulse = points.currentImpulse;
            points.axisVelocity = relativePointVelocity(patch, m_system.velocity.data()) + points.bias;
            wrong = larger(wrong, lawViolationSquared(points, patch.friction, 0, false));
            support = larger(support, points.currentImpulse.x * points.inverseEffectiveMass);
        }
        violation = sqrt(largest(wrong));
        if (violation <= allowed) return;
        m_system.setSoftness(std::max(kRestSoftness, std::min(kImpactSoftness, allowed / largest(support))));
    }
}

} // namespace kp
