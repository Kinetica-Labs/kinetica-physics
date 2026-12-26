#include "LinkageEnergy.hpp"

#include <algorithm>
#include <limits>
#include <utility>

namespace kp {
namespace {

constexpr Real kInfinity = std::numeric_limits<Real>::infinity();

// Σ ½ m v² + ½ ω · I ω, Дж. Инерция — настоящая, а не поднятая: иначе подъём сам выглядел бы приростом энергии.
Real kineticEnergy(const StepArray<LinkedBody>& bodies, const StepArray<BodyState>& states) {
    Real energy = 0;
    for (const LinkedBody& body : bodies) {
        if (!body.data->isDynamic) continue;
        const BodyState& state = states[body.index];
        const Vector3 speed = toReal(state.linearVelocity);
        const FloatRotation orientation = product(state.deltaRotation, body.orientation);
        const Vector3 spin = toReal(orientation.rotateInverse(state.angularVelocity));
        const Vector3 inertia = toReal(body.inertia);
        energy += (speed.dot(speed) / Real(body.data->inverseMass) + inertia.x * spin.x * spin.x +
                   inertia.y * spin.y * spin.y + inertia.z * spin.z * spin.z) / 2;
    }
    return energy;
}

// Работа сил кадра F за подшаг: в скорость она вошла как F h · (v − ½ h F/m), v — скорость до толчка, а тело пройдёт
// h v′, v′ — после. Ответ — разница, Дж: столько энергии прибавит сам сдвиг.
Real excessWork(const StepArray<LinkedBody>& bodies, const StepArray<BodyState>& states) {
    Real excess = 0;
    for (const LinkedBody& body : bodies) {
        if (!body.data->isDynamic) continue;
        const Vector3 gain = toReal(body.data->linearGain);
        const Vector3 change = toReal(body.startVelocity) - toReal(states[body.index].linearVelocity) -
                               Real(0.5) * gain;
        excess += gain.dot(change) / Real(body.data->inverseMass);
    }
    return excess;
}

} // namespace

LinkageEnergy::LinkageEnergy(const StepArray<int>& members, const StepArray<PointLockRow>& rows,
                             const StepArray<LinkedBody>& linked, const std::vector<Body>& bodies, float h) {
    Real pull = 0;
    for (const LinkedBody& body : linked) {
        if (body.data->isDynamic) {
            pull += toReal(body.data->linearGain).length() / Real(body.data->inverseMass) / Real(h);
        } else {
            m_isAnchored = true;
            m_isDriven |= isDriven(bodies[body.index]);
        }
    }
    Real length = 0;
    for (const int member : members) {
        const PointLockRow& row = rows[member];
        if (row.isDynamicA) length += toReal(row.armA).length();
        if (row.isDynamicB) length += toReal(row.armB).length();
        m_gain += Real(row.gainedEnergy);
    }
    m_scale = pull * length;
}

void LinkageEnergy::beforePush(const StepArray<LinkedBody>& linked, const StepArray<BodyState>& states) {
    m_start = kineticEnergy(linked, states);
}

void LinkageEnergy::afterPush(const StepArray<LinkedBody>& linked, const StepArray<BodyState>& states) {
    m_startGain = m_gain + excessWork(linked, states);
}

void LinkageEnergy::removeGain(const StepArray<LinkedBody>& linked, StepArray<BodyState>& states) {
    if (m_isDriven) return;
    const Real energy = kineticEnergy(linked, states);
    const Real most = kMostGainedEnergy * (m_start + m_scale);
    // Трения и касаний у цепочки нет: потеря — это ошибка схемы. Сначала она гасит накопленную прибыль, остаток
    // возвращается.
    const Real leastKept = std::exchange(m_returnsLoss, false) ? std::min(m_gain, Real(0)) : -kInfinity;
    m_gain = m_startGain + energy - m_start;
    const Real wanted = std::max(leastKept, std::min(m_gain, most));
    if (m_gain == wanted) return;
    changeEnergy(linked, states, energy, wanted - m_gain);
    m_gain = wanted;
}

// Прибавляет change, Дж, движению относительно центра масс, если цепочка летит, или относительно опоры.
void LinkageEnergy::changeEnergy(const StepArray<LinkedBody>& linked, StepArray<BodyState>& states, Real energy,
                                 Real change) const {
    Real mass = 0;
    Vector3 momentum{};
    for (const LinkedBody& body : linked) {
        if (m_isAnchored || !body.data->isDynamic) continue;
        mass += 1 / Real(body.data->inverseMass);
        momentum = momentum + (1 / Real(body.data->inverseMass)) * toReal(states[body.index].linearVelocity);
    }
    const Vector3 common = mass > 0 ? (1 / mass) * momentum : Vector3{};
    const Real relative = energy - mass * common.dot(common) / 2;
    const Real kept = relative + change > 0 ? sqrt(1 + change / relative) : 0;
    const Float3 shift{float((1 - kept) * common.x), float((1 - kept) * common.y), float((1 - kept) * common.z)};
    for (const LinkedBody& body : linked) {
        if (!body.data->isDynamic) continue;
        BodyState& state = states[body.index];
        state.linearVelocity = float(kept) * state.linearVelocity + shift;
        state.angularVelocity = float(kept) * state.angularVelocity;
    }
}

void LinkageEnergy::store(const StepArray<int>& members, StepArray<PointLockRow>& rows) const {
    for (const int member : members) rows[member].gainedEnergy = float(m_gain / Real(members.size()));
}

} // namespace kp
