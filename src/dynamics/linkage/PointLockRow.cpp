#include "PointLockRow.h"
#include "body/PoseIntegration.h"

#include <joints/SingleFreedomJoint.h>

#include <cmath>

namespace kp {
namespace {

FloatRotation conjugate(FloatRotation q) { return {-1.0f * q.vectorPart, q.scalarPart}; }

float dot(FloatRotation a, FloatRotation b) { return a.vectorPart.dot(b.vectorPart) + a.scalarPart * b.scalarPart; }

// Эффективная масса точки — обратная к её отклику на импульс (b3SolvePointConstraint):
//   response = (mA⁻¹ + mB⁻¹)·1 − [rA]× IA⁻¹ [rA]× − [rB]× IB⁻¹ [rB]×, где 1 — единичная матрица.
Symmetric<float> pointMass(const PointLockRow& joint, Float3 armA, Float3 armB) {
    const auto column = [&](Float3 e) {
        return (joint.inverseMassA + joint.inverseMassB) * e + joint.inverseInertiaA.apply(armA.cross(e)).cross(armA) +
               joint.inverseInertiaB.apply(armB.cross(e)).cross(armB);
    };
    const Float3 x = column({1, 0, 0});
    const Float3 y = column({0, 1, 0});
    const Float3 z = column({0, 0, 1});
    return inverse({x.x, x.y, x.z, y.y, y.z, z.z});
}

} // namespace

bool isSolvedByLines(const Joint& joint) {
    if (joint.lineLock()) return true;
    const SingleFreedomJoint* source = joint.singleFreedom();
    return source && !source->pointLock();
}

// Обратная к симметричной 3 × 3 матрице через алгебраические дополнения; у вырожденной — нуль.
Symmetric<float> inverse(const Symmetric<float>& k) {
    const float cofactorXX = k.yy * k.zz - k.yz * k.yz;
    const float cofactorXY = k.xz * k.yz - k.xy * k.zz;
    const float cofactorXZ = k.xy * k.yz - k.yy * k.xz;
    const float determinant = k.xx * cofactorXX + k.xy * cofactorXY + k.xz * cofactorXZ;
    if (std::abs(determinant) <= kSingularDeterminant) return {};
    const float inverseDeterminant = 1.0f / determinant;
    return {inverseDeterminant * cofactorXX,
            inverseDeterminant * cofactorXY,
            inverseDeterminant * cofactorXZ,
            inverseDeterminant * (k.xx * k.zz - k.xz * k.xz),
            inverseDeterminant * (k.xy * k.xz - k.xx * k.yz),
            inverseDeterminant * (k.xx * k.yy - k.xy * k.xy)};
}

// Поворот системы B относительно A; знак B выбран так, чтобы угол лежал в [−π, π].
FloatRotation relativeTurn(FloatRotation frameA, FloatRotation frameB) {
    if (dot(frameA, frameB) < 0) frameB = {-1.0f * frameB.vectorPart, -frameB.scalarPart};
    return product(conjugate(frameA), frameB);
}

// Вектор поворота, возвращающего q = (v, s) к тождественному: 2·vec((−v, 1 − s)·q*), как b3DeltaQuatToRotation
// у Box3D. В точной арифметике это −2·v при s ≥ 0.
Float3 turnBackToIdentity(FloatRotation q) {
    if (q.scalarPart < 0) q = {-1.0f * q.vectorPart, -q.scalarPart};
    return 2.0f * product(FloatRotation{-1.0f * q.vectorPart, 1 - q.scalarPart}, conjugate(q)).vectorPart;
}

// Оси двух запертых поворотов шарнира, мир: ½ R_A (s·e + v × e), e = y и z, где (v, s) — относительный поворот.
void setHingeAxes(FloatRotation frameA, FloatRotation turn, PointLockRow& joint) {
    const auto axis = [&](Float3 e) { return 0.5f * frameA.rotate(turn.scalarPart * e + turn.vectorPart.cross(e)); };
    joint.perpY = axis({0, 1, 0});
    joint.perpZ = axis({0, 0, 1});
}

// Угловой импульс запертых поворотов за подшаг, Н·м·с, в осях мира.
Float3 turnImpulse(const PointLockRow& joint) {
    if (joint.turns == TurnLock::acrossAxis)
        return joint.angularImpulse.x * joint.perpY + joint.angularImpulse.y * joint.perpZ;
    if (joint.turns == TurnLock::all) return joint.angularImpulse;
    return {};
}

// Телу a — минус импульс, телу b — плюс; angularA и angularB — моменты импульса на каждое тело.
void applyImpulse(BodyState& a, BodyState& b, const PointLockRow& joint, Float3 linear, Float3 angularA,
                  Float3 angularB) {
    a.linearVelocity = a.linearVelocity - joint.inverseMassA * linear;
    a.angularVelocity = a.angularVelocity - joint.inverseInertiaA.apply(angularA);
    b.linearVelocity = b.linearVelocity + joint.inverseMassB * linear;
    b.angularVelocity = b.angularVelocity + joint.inverseInertiaB.apply(angularB);
}

Symmetric<float> rotatedInertia(const Symmetric<float>& s, FloatRotation q) {
    const Float3 x = q.rotate({1, 0, 0});
    const Float3 y = q.rotate({0, 1, 0});
    const Float3 z = q.rotate({0, 0, 1});
    const Float3 ux = s.xx * x + s.xy * y + s.xz * z;
    const Float3 uy = s.xy * x + s.yy * y + s.yz * z;
    const Float3 uz = s.xz * x + s.yz * y + s.zz * z;
    return {ux.x * x.x + uy.x * y.x + uz.x * z.x, ux.x * x.y + uy.x * y.y + uz.x * z.y,
            ux.x * x.z + uy.x * y.z + uz.x * z.z, ux.y * x.y + uy.y * y.y + uz.y * z.y,
            ux.y * x.z + uy.y * y.z + uz.y * z.z, ux.z * x.z + uy.z * y.z + uz.z * z.z};
}

void storeVelocities(StepArray<BodyState>& states, const PointLockRow& joint, const BodyState& a, const BodyState& b) {
    if (joint.isDynamicA) {
        states[joint.a].linearVelocity = a.linearVelocity;
        states[joint.a].angularVelocity = a.angularVelocity;
    }
    if (joint.isDynamicB) {
        states[joint.b].linearVelocity = b.linearVelocity;
        states[joint.b].angularVelocity = b.angularVelocity;
    }
}

void refreshArms(PointLockRow& joint, const BodyState& a, const BodyState& b) {
    joint.currentArmA = a.deltaRotation.rotate(joint.armA);
    joint.currentArmB = b.deltaRotation.rotate(joint.armB);
}

void refreshPoint(PointLockRow& joint, const BodyState& a, const BodyState& b) {
    refreshArms(joint, a, b);
    joint.currentMass = pointMass(joint, joint.currentArmA, joint.currentArmB);
}

Float3 pointSpeed(const PointLockRow& joint, const BodyState& a, const BodyState& b) {
    return b.linearVelocity + b.angularVelocity.cross(joint.currentArmB) - a.linearVelocity -
           a.angularVelocity.cross(joint.currentArmA);
}

Float3 pointError(const PointLockRow& joint, const BodyState& a, const BodyState& b) {
    return (b.deltaPosition - a.deltaPosition) + (joint.currentArmB - joint.currentArmA) + joint.deltaCenter;
}

void pushPoint(PointLockRow& joint, BodyState& a, BodyState& b, Float3 impulse) {
    joint.linearImpulse = joint.linearImpulse + impulse;
    applyImpulse(a, b, joint, impulse, joint.currentArmA.cross(impulse), joint.currentArmB.cross(impulse));
}

} // namespace kp
