#include "ConeKick.hpp"
#include "ConeMath.hpp"
#include "JointArcs.hpp"

namespace kp {

namespace {

constexpr Real kMostArcShare = 4; // |θ| поправки Эйткена: дальше прямая по двум точкам не заслуживает веры

using Twist = ConeSystem::Twist;

// Полосы пружин: границы их импульса совпадают или полоса упругая.
LaneMask isSpring(const ConePatch& patch) {
    const Lanes zero{};
    if (!patch.isLine) return zero > zero;
    const LaneMask isKnown = (patch.highest <= patch.lowest) & (patch.lowest * patch.lowest > zero);
    return (patch.isPlaced <= zero) & (isKnown | (patch.elasticity + patch.viscosity > zero));
}

// Импульсы тел в twists — в их скорости M⁻¹ p; у опоры без массы скорость нулевая.
void momentaToVelocities(const ConeSystem& system, StepArray<ConeSystem::Twist>& twists) {
    for (size_t b = 0; b < system.bodies.size(); ++b) twists[b] = velocityFromMomentum(system.bodies[b], twists[b]);
    twists.back() = {};
}

// Прибавка скорости M⁻¹ Jᵀ p от одних пружин.
void measureSpringGain(const ConeSystem& system, StepArray<ConeSystem::Twist>& gain) {
    for (const ConePatch& patch : system.patches)
        if (patch.isLine) accumulateImpulses(patch, pick(isSpring(patch), patch.impulse, Lanes3{}), gain.data());
    momentaToVelocities(system, gain);
}

} // namespace

void ConeKick::startFrame() {
    share = Real(0.5);
    isCalm = true;
    isWarm = isTurning = false;
    slack = 0;
}

void ConeKick::measureForceSpeed(const ConeSystem& system) {
    Real largestSquared = 0;
    for (const ConeBody& body : system.bodies)
        largestSquared = std::max(largestSquared, sum(body.gain.linear * body.gain.linear));
    forceSpeed = sqrt(largestSquared);
}

void ConeKick::measureContactSpeed() {
    Real largestSquared = 0;
    for (const Twist& gain : contactGain) largestSquared = std::max(largestSquared, sum(gain.linear * gain.linear));
    contactSpeed = sqrt(largestSquared);
}

// Прибавка скорости M⁻¹ Jᵀ λ от импульсов, которые точки оставили в прошлый толчок.
void ConeKick::warmStart(const ConeSystem& system) {
    std::fill(contactGain.begin(), contactGain.end(), Twist{});
    for (const ConePatch& patch : system.patches) accumulateImpulses(patch, patch.impulse, contactGain.data());
    momentaToVelocities(system, contactGain);
    isWarm = true;
}

// Импульсы прошлого толчка — начало решения, только если цель D(λ) = ½ |v + M⁻¹ Jᵀ λ|²_M + λ · b с ними не
// больше, чем без них. Иначе берётся лучшая точка луча s λ, 0 ≤ s ≤ 1: цель меняется на
// share · (s · slope + s² · share · curvature / 2). Импульсы удара больше не нужны, а лёгкое тело между
// тяжёлыми от них улетает: мягкий круг оставляет от каждого импульса долю ε.
//
// Импульсы пружин p известны заранее и не убавляются: им отвечают остальные, поэтому v для них — уже с M⁻¹ Jᵀ p.
void ConeKick::shrinkWarmStart(ConeSystem& system) {
    StepArray<Twist> springGain(contactGain.size(), Twist{});
    if (system.hasLines) measureSpringGain(system, springGain);
    Real slope = 0, curvature = 0;
    for (size_t b = 0; b < system.bodies.size(); ++b) {
        const Twist gain = contactGain[b] - springGain[b];
        const Twist pull = momentum(system.bodies[b], gain);
        slope += dot(pull, freeFlightVelocity(system.bodies[b], share) + all(share) * springGain[b]);
        curvature += dot(pull, gain);
    }
    Lanes work{};
    for (size_t i = 0; i < system.patches.size(); ++i) {
        const ConePatch& patch = system.patches[i];
        work += pick(isSpring(patch), Lanes{},
                     dot(patch.impulse, patch.drivenVelocity) +
                         patch.impulse.x * allowedApproachSpeed(patch, system.points[i], system.substep));
    }
    slope += sum(work);
    if (slope + share * curvature / 2 <= 0) return;

    const Lanes part = all(std::max(Real(0), std::min(Real(1), -slope / (share * curvature))));
    for (ConePatch& patch : system.patches) patch.impulse = pick(isSpring(patch), patch.impulse, part * patch.impulse);
    for (size_t b = 0; b < contactGain.size(); ++b)
        contactGain[b] = springGain[b] + part * (contactGain[b] - springGain[b]);
}

void ConeKick::startVelocities(ConeSystem& system) const {
    for (size_t b = 0; b < system.bodies.size(); ++b)
        system.velocity[b] = freeFlightVelocity(system.bodies[b], share) + all(share) * contactGain[b];
    system.velocity.back() = {};
}

// Точка, закреплённая на теле, идёт за подшаг по дуге, а не по касательной: к скорости J v прибавляется ½ h ω
// × (ω × r). Без этого висящее тело каждый подшаг уходило бы от опоры на ½ (ω h)² r, выталкивание поднимало
// бы его обратно, и маятник раскачивался бы сам.
//
// У скорости конца кадра (последнего толчка) поправки нет: она касательна к связи (RATTLE, Andersen 1983).
// Нет её и в ударе: удар мгновенный, и прежнего вращения после него нет. Зажатому со всех сторон телу дуга
// велит разойтись со всеми соседями сразу: ответа нет, импульсы растут без границы, и оборванный круг
// превращает их в скорость.
//
// Сочленению дуга нужна и в ударе: иначе оно разошлось бы. Берётся она точной, вместе с уже накопленным расхождением.
void ConeKick::turnArms(ConeSystem& system, bool turning) {
    if (!turning && !isTurning && !system.hasJoints) return;
    isTurning = turning;

    const auto inward = [&](int body, const Lanes3& arm) {
        const Lanes3 spin = wide(system.velocity[body].angular);
        return cross(spin, cross(spin, arm));
    };
    for (size_t i = 0; i < system.patches.size(); ++i) {
        ConePatch& patch = system.patches[i];
        patch.arcVelocity = Lanes3{};
        if (patch.isJoint) {
            if (bodiesMove) patch.arcVelocity = m_hasNextArc ? m_nextArc[i] : arcVelocityOf(system, i);
            continue;
        }
        if (turning)
            patch.arcVelocity = (system.substep / 2) * system.points[i].live *
                                (patch.centripetal + toAxes(patch, patch.pinnedB * inward(patch.b, patch.armB) -
                                                                       patch.pinnedA * inward(patch.a, patch.armA)));
    }
}

Real ConeKick::jointArcError(ConeSystem& system) {
    for (size_t b = 0; b < system.bodies.size(); ++b) system.velocity[b] = system.bodies[b].velocity;
    std::swap(m_arcError, m_lastArcError);
    m_arcError.assign(system.patches.size(), Lanes3{});
    Lanes worst{};
    for (size_t i = 0; i < system.patches.size(); ++i) {
        if (!system.patches[i].isJoint) continue;
        const Lanes3 off = arcVelocityOf(system, i) - system.patches[i].arcVelocity;
        m_arcError[i] = off;
        worst = larger(worst, dot(off, off));
    }
    return sqrt(largest(worst));
}

void ConeKick::restartArcs() {
    m_arcSolves = 0;
    m_arcShare = 1;
    m_hasNextArc = false;
}

void ConeKick::improveArcs(const ConeSystem& system) {
    if (++m_arcSolves < 2) return;
    Real along = 0, squared = 0;
    for (size_t i = 0; i < m_arcError.size(); ++i) {
        const Lanes3 change = m_arcError[i] - m_lastArcError[i];
        along += sum(dot(m_lastArcError[i], change));
        squared += sum(dot(change, change));
    }
    if (squared > 0) m_arcShare *= -along / squared;
    m_arcShare = std::max(-kMostArcShare, std::min(kMostArcShare, m_arcShare));
    m_nextArc.resize(system.patches.size());
    for (size_t i = 0; i < m_nextArc.size(); ++i)
        m_nextArc[i] = system.patches[i].arcVelocity + all(m_arcShare) * m_arcError[i];
    m_hasNextArc = true;
}

} // namespace kp
