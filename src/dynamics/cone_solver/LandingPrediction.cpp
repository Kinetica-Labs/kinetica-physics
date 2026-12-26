#include "LandingPrediction.hpp"
#include "ConeMath.hpp"

namespace kp {

namespace {

// Предсказание нужно, если точки сходятся быстрее стольких скоростей от внешних сил за подшаг. Медленнее —
// тела лежат, и точек, которых решение не ждёт, единицы.
constexpr Real kLandingSpeedRatio = 4;
constexpr int kMaxSweeps = 8;      // обходов площадок вперёд и назад: хватает волне, которая идёт поперёк их порядка
constexpr int kPointsPerPatch = 4; // столько точек в площадке и полос в Lanes

} // namespace

void LandingPrediction::predictHolding(Real share, Real forceSpeed) {
    start(share);
    if (!willTouch(kLandingSpeedRatio * forceSpeed)) return;

    const Lanes touchSpeed = all(-kTouchTolerance * forceSpeed);
    const size_t count = m_system.patches.size();
    bool isMoreReached = true;
    for (int sweep = 0; isMoreReached && sweep < kMaxSweeps; ++sweep) {
        isMoreReached = false;
        for (size_t k = 0; k < count; ++k) isMoreReached |= propagate(sweep % 2 ? count - 1 - k : k, touchSpeed);
    }
}

// Скорость тела до остановки: летящее ускоряют силы, а у лежащего их держат прежние импульсы. Лежит тело, у
// которого есть держащая точка; пока скорости не выбраны, m_isReached временно помечает именно такие тела.
void LandingPrediction::start(Real share) {
    m_velocityBefore.resize(m_system.velocity.size());
    m_isReached.assign(m_system.velocity.size(), 0);
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        if (m_system.patches[i].isJoint || !any(m_system.points[i].holding > Lanes{})) continue;
        m_isReached[m_system.patches[i].a] = 1;
        m_isReached[m_system.patches[i].b] = 1;
    }

    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const bool isLying = m_isReached[b];
        m_velocityBefore[b] = isLying ? m_system.bodies[b].velocity : freeFlightVelocity(m_system.bodies[b], share);
        m_isReached[b] = 0;
    }
    m_velocityBefore.back() = {};
    m_isReached.back() = 1; // опора без массы остановлена с самого начала
    m_velocityAfter = m_velocityBefore;
}

bool LandingPrediction::willTouch(Real speed) const {
    for (size_t i = 0; i < m_system.patches.size(); ++i)
        if (any(closingSpeed(i, m_velocityBefore, m_velocityBefore) < all(-speed))) return true;
    return false;
}

// Скорость сближения точек площадки, если у тела a скорости из velocitiesA, а у тела b — из velocitiesB, вместе
// с разрешённым сближением; меньше нуля — за подшаг сойдутся.
Lanes LandingPrediction::closingSpeed(size_t patchIndex, const StepArray<Twist>& velocitiesA,
                                      const StepArray<Twist>& velocitiesB) const {
    const ConePatch& patch = m_system.patches[patchIndex];
    const ConePoints& points = m_system.points[patchIndex];
    const Twist& a = velocitiesA[patch.a];
    const Twist& b = velocitiesB[patch.b];
    const Lanes3 u = (wide(b.linear) - wide(a.linear)) +
                     (cross(wide(b.angular), patch.armB) - cross(wide(a.angular), patch.armA));
    return pick(points.live > Lanes{}, toAxes(patch, u).x + biasVelocity(patch, points, m_system.substep).x, Lanes{});
}

// Шаг прохода через площадку. Ответ — дошёл ли проход до нового тела.
bool LandingPrediction::propagate(size_t patchIndex, const Lanes& touchSpeed) {
    const ConePatch& patch = m_system.patches[patchIndex];
    if (patch.isJoint) return false;
    ConePoints& points = m_system.points[patchIndex];
    const bool isReachedA = m_isReached[patch.a];
    const bool isReachedB = m_isReached[patch.b];
    if (!isReachedA && !isReachedB) return false;

    // Точки, которые сойдутся, будут держать. Берётся наименьшее из трёх сближений: оба тела после остановки,
    // одно из них до неё. Тело, вставшее на одну опору, встанет и на соседнюю, до которой проход ещё не дошёл.
    const Lanes now = closingSpeed(patchIndex, m_velocityAfter, m_velocityAfter);
    const Lanes soonest = smaller(now, smaller(closingSpeed(patchIndex, m_velocityBefore, m_velocityAfter),
                                               closingSpeed(patchIndex, m_velocityAfter, m_velocityBefore)));
    const LaneMask meets = (points.holding == Lanes{}) & (soonest < touchSpeed);
    if (any(meets)) {
        points.holding = pick(meets, all(1), points.holding);
        m_system.isFactorForHolding = false;
    }
    if ((isReachedA && isReachedB) || !any(points.holding > Lanes{})) return false;

    stopBody(patchIndex, isReachedA, now);
    return true;
}

// Второе тело площадки, до которого проход доходит сейчас, останавливается: вдоль нормали точки, которая
// сойдётся раньше прочих, гасится скорость сближения.
void LandingPrediction::stopBody(size_t patchIndex, bool isReachedA, const Lanes& now) {
    const ConePatch& patch = m_system.patches[patchIndex];
    int earliest = 0;
    for (int k = 1; k < kPointsPerPatch; ++k) earliest = now[k] < now[earliest] ? k : earliest;

    // Нормаль выбранной точки лежит в первых трёх числах, четвёртое пустое.
    const Lanes stop = now[earliest] *
                       Lanes{patch.axes[0].x[earliest], patch.axes[0].y[earliest], patch.axes[0].z[earliest], 0};
    if (isReachedA)
        m_velocityAfter[patch.b].linear -= stop;
    else
        m_velocityAfter[patch.a].linear += stop;
    m_isReached[isReachedA ? patch.b : patch.a] = 1;
}

} // namespace kp
