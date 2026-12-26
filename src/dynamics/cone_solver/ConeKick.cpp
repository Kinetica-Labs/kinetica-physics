#include "ConeKick.hpp"
#include "ConeMath.hpp"
#include "JointArcs.hpp"

namespace kp {

namespace {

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

void ConeKick::begin(ConeSystem& system) {
    warmStart(system);
    shrinkWarmStart(system);
    measureContactSpeed();
    startVelocities(system, share);
    turnArms(system, bodiesMove);
}

void ConeKick::warmStart(const ConeSystem& system) {
    if (isWarm) return;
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
    for (auto [patch, points] : system.eachPatch()) {
        work += pick(isSpring(patch), Lanes{},
                     dot(patch.impulse, patch.drivenVelocity) +
                         patch.impulse.x * allowedApproachSpeed(patch, points, system.substep));
    }
    slope += sum(work);
    if (slope + share * curvature / 2 <= 0) return;

    const Lanes part = all(std::max(Real(0), std::min(Real(1), -slope / (share * curvature))));
    for (ConePatch& patch : system.patches) patch.impulse = pick(isSpring(patch), patch.impulse, part * patch.impulse);
    for (size_t b = 0; b < contactGain.size(); ++b)
        contactGain[b] = springGain[b] + part * (contactGain[b] - springGain[b]);
}

void ConeKick::startVelocities(ConeSystem& system, Real ofShare) const {
    for (size_t b = 0; b < system.bodies.size(); ++b)
        system.velocity[b] = freeFlightVelocity(system.bodies[b], ofShare) + all(ofShare) * contactGain[b];
    system.velocity.back() = {};
}

// Точка, закреплённая на теле, идёт за подшаг по дуге, а не по касательной: к скорости J v прибавляется
//   ½ h ω × (ω × r).
// Без этого висящее тело каждый подшаг уходило бы от опоры на ½ (ω h)² r, выталкивание поднимало бы его обратно, и
// маятник раскачивался бы сам.
//
// Где поправки нет:
//   — у скорости конца кадра, то есть у последнего толчка: она касательна к связи (RATTLE, Andersen 1983);
//   — в ударе: он мгновенный, и прежнего вращения после него нет. Зажатому со всех сторон телу дуга велела бы разойтись
//     со всеми соседями сразу: ответа у такой задачи нет, и импульсы росли бы без границы.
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
            if (bodiesMove) patch.arcVelocity = arcs.next(system, i);
            continue;
        }
        if (turning)
            patch.arcVelocity = (system.substep / 2) * system.points[i].live *
                                (patch.centripetal + toAxes(patch, patch.pinnedB * inward(patch.b, patch.armB) -
                                                                       patch.pinnedA * inward(patch.a, patch.armA)));
    }
}

} // namespace kp
