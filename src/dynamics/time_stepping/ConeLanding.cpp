#include "ConeMath.h"
#include <dynamics/time_stepping/ConeLanding.h>

namespace kp {

namespace {

constexpr Real kLanding = 4; // скоростей от тяжести за подшаг: сходятся медленнее — это покой, и точек, которых решение не ждёт, единицы
constexpr int kSweeps = 8;   // обходов вперёд и назад: хватает волне, которая идёт поперёк порядка площадок

} // namespace

void ConeLanding::foresee(Real share, Real gained) {
    start(share);
    if (!lands(kLanding * gained)) return;
    const size_t count = m_system.patches.size();
    bool more = true;
    for (int sweep = 0; more && sweep < kSweeps; ++sweep) {
        more = false;
        for (size_t k = 0; k < count; ++k) more |= reach(sweep % 2 ? count - 1 - k : k, all(-kTouch * gained));
    }
}

// Летящее тело ускоряют силы, а у лежащего их держат прежние импульсы.
void ConeLanding::start(Real share) {
    m_before.resize(m_system.velocity.size()), m_known.assign(m_system.velocity.size(), 0);
    for (size_t i = 0; i < m_system.patches.size(); ++i)
        if (any(m_system.points[i].grip > Lanes{})) m_known[size_t(m_system.patches[i].a)] = m_known[size_t(m_system.patches[i].b)] = 1;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_before[b] = m_known[b] ? m_system.bodies[b].velocity : freed(m_system.bodies[b], share), m_known[b] = 0;
    m_before.back() = {}, m_known.back() = 1, m_after = m_before;
}

bool ConeLanding::lands(Real speed) const {
    for (size_t i = 0; i < m_system.patches.size(); ++i)
        if (any(closing(i, m_before, m_before) < all(-speed))) return true;
    return false;
}

// Скорость точек вместе с разрешённым сближением: меньше нуля — за подшаг сойдутся.
Lanes ConeLanding::closing(size_t patch, const StepArray<Twist>& ofA, const StepArray<Twist>& ofB) const {
    const ConePatch& p = m_system.patches[patch];
    const ConePoints& c = m_system.points[patch];
    const Twist &a = ofA[size_t(p.a)], &b = ofB[size_t(p.b)];
    const Lanes3 u = (wide(b.linear) - wide(a.linear)) + (cross(wide(b.angular), p.armB) - cross(wide(a.angular), p.armA));
    return pick(c.live > Lanes{}, toAxes(p, u).x + allowed(p, c, m_system.substep).x, Lanes{});
}

// Шаг прохода через площадку; ответ — дошёл ли он до нового тела.
bool ConeLanding::reach(size_t patch, const Lanes& touch) {
    const ConePatch& p = m_system.patches[patch];
    ConePoints& c = m_system.points[patch];
    const size_t a = size_t(p.a), b = size_t(p.b);
    const bool knownA = m_known[a], knownB = m_known[b];
    if (!knownA && !knownB) return false;
    // Тело, вставшее на одну опору, встанет и на соседнюю, до которой уже не дойдёт.
    const Lanes now = closing(patch, m_after, m_after), soonest = smaller(now, smaller(closing(patch, m_before, m_after), closing(patch, m_after, m_before)));
    const LaneMask meets = (c.grip == Lanes{}) & (soonest < touch);
    if (any(meets)) c.grip = pick(meets, all(1), c.grip), m_system.fits = false;
    if ((knownA && knownB) || !any(c.grip > Lanes{})) return false;
    int first = 0; // точка, которая сойдётся раньше прочих: скорость гасится вдоль её нормали
    for (int k = 1; k < 4; ++k) first = now[k] < now[first] ? k : first;
    const Lanes stop = now[first] * Lanes{p.axes[0].x[first], p.axes[0].y[first], p.axes[0].z[first], 0};
    if (knownA) m_after[b].linear -= stop;
    else m_after[a].linear += stop;
    m_known[knownA ? b : a] = 1;
    return true;
}

} // namespace kp
