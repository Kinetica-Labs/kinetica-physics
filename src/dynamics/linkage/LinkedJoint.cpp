#include "LinkedJoint.hpp"

namespace kp {
namespace {

// Скорость, с которой ошибка исчезнет за подшаг h, но не быстрее 3 м/с (рад/с): разведённые силой тела сходятся
// не рывком.
Float3 repairRate(Float3 error, float h) {
    constexpr float kFastestRepair = 3.0f;
    const float speed = squareRoot(error.dot(error)) / h;
    return ((speed > kFastestRepair ? kFastestRepair / speed : 1.0f) / h) * error;
}

LinkageRow rowOf(const LinkedJoint& joint, Float3 point, Float3 spin, Float3 turnRepair) {
    return {Real(point.x), Real(point.y), Real(point.z), Real(spin.dot(joint.axes[0]) + turnRepair.x),
            Real(spin.dot(joint.axes[1]) + turnRepair.y), Real(spin.dot(joint.axes[2]) + turnRepair.z)};
}

} // namespace

std::array<Vector3, 6> unitMoments(Float3 arm, const Float3* axes) {
    const Vector3 r = toReal(arm);
    return {r.cross({1, 0, 0}), r.cross({0, 1, 0}), r.cross({0, 0, 1}),
            toReal(axes[0]), toReal(axes[1]), toReal(axes[2])};
}

LinkageRow separationRate(const LinkedJoint& joint, const PointLockRow& row, const StepArray<BodyState>& states) {
    const BodyState& a = states[row.a];
    const BodyState& b = states[row.b];
    return rowOf(joint, pointSpeed(row, a, b), b.angularVelocity - a.angularVelocity, {});
}

// turnDrift для сочленения. Толчок уточняется по прошлому ответу, и сходится это, пока тело поворачивается за подшаг
// меньше чем на радиан; тело, которое крутится быстрее, получает уход одного радиана (как arcOf в JointArcs.cpp).
static Float3 arcDrift(Float3 spin, Float3 arm, float h) {
    constexpr float kMostTurn = 1.0f; // рад
    const float turnSquared = h * h * spin.dot(spin);
    if (turnSquared > kMostTurn * kMostTurn) spin = (kMostTurn / squareRoot(turnSquared)) * spin;
    return turnDrift(spin, arm, h);
}

// К скоростям добавлены уход концов плеч (arcDrift) и уход осей −½ h ω_a × ω_b.
LinkageRow averageSeparationRate(const LinkedJoint& joint, const PointLockRow& row, const StepArray<BodyState>& states,
                                 const StepArray<LinkedBody>& bodies, float h) {
    const BodyState& a = states[row.a];
    const BodyState& b = states[row.b];
    const Float3 middleA = bodies[size_t(joint.a)].turn.middle;
    const Float3 middleB = bodies[size_t(joint.b)].turn.middle;
    const Float3 point = b.linearVelocity - a.linearVelocity + middleB.cross(row.currentArmB) -
                         middleA.cross(row.currentArmA) + arcDrift(middleB, row.currentArmB, h) -
                         arcDrift(middleA, row.currentArmA, h) + repairRate(joint.pointError, h);
    const Float3 spin = middleB - middleA - (0.5f * h) * middleA.cross(middleB);
    return rowOf(joint, point, spin, repairRate(joint.turnError, h));
}

} // namespace kp
