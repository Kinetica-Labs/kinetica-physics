#pragma once
// Массы площадки на кадр для проходов по касаниям: нормальная масса каждой точки, центр площадки для трения и
// кручения, массы трения, кручения и качения. Плечи в формулах импульсов остаются теми, что были
// в начале кадра, поэтому массы считаются один раз. Вычисление масс точек и взвешенного центра сразу для
// восьми площадок разной длины адаптировано из b3PrepareConstraintW у Box3D.

#include "ContactList.h"
#include "SubstepSettings.h"
#include "math/FloatLanes.h"

namespace kp {

// Центр площадки — среднее её точек. До зазора kFullWeightSeparation точка тянет центр в полную силу, а к
// вдвое большему зазору вес падает до нуля: дальние точки ещё не касаются и не должны уводить центр трения от
// места касания.
constexpr float kFullWeightSeparation = 0.02f; // м
constexpr float kLeastWeight = 1e-10f;         // чтобы сумма весов не обнулялась, если все точки далеко

// Обратная к симметричной матрице; у вырожденной — ноль.
template<class T> Symmetric<T> inverseOf(const Symmetric<T>& m) {
    const T cofactorXX = m.yy * m.zz - m.yz * m.yz;
    const T cofactorXY = m.xz * m.yz - m.xy * m.zz;
    const T cofactorXZ = m.xy * m.yz - m.xz * m.yy;
    const T inverseDeterminant = inversePositive(m.xx * cofactorXX + m.xy * cofactorXY + m.xz * cofactorXZ);
    return {inverseDeterminant * cofactorXX,
            inverseDeterminant * cofactorXY,
            inverseDeterminant * cofactorXZ,
            inverseDeterminant * (m.xx * m.zz - m.xz * m.xz),
            inverseDeterminant * (m.xy * m.xz - m.xx * m.yz),
            inverseDeterminant * (m.xx * m.yy - m.xy * m.xy)};
}

// Отклик K: какую скорость скольжения и вращения вокруг нормали даёт единичный импульс трения (t1, t2, кручение),
//   Kᵢⱼ = (mA⁻¹ + mB⁻¹) δᵢⱼ + Σ (c × tᵢ)·I⁻¹(c × tⱼ),   Kᵢₙ = Σ (c × tᵢ)·I⁻¹n,   Kₙₙ = Σ n·I⁻¹n,
// где c — плечо центра площадки, сумма — по двум телам. canTwist — полосы, где точек больше одной: одна точка
// кручению не противится.
template<class T, class Mask> void prepareFriction(Patch<T>& patch, Mask canTwist) {
    const T zero{};
    const T one = splat<T>(1);
    const T inverseMass = patch.inverseMassA + patch.inverseMassB;
    const auto a1 = patch.centerArmA.cross(patch.tangent1);
    const auto a2 = patch.centerArmA.cross(patch.tangent2);
    const auto b1 = patch.centerArmB.cross(patch.tangent1);
    const auto b2 = patch.centerArmB.cross(patch.tangent2);
    const auto spinA1 = patch.inverseInertiaA.apply(a1);
    const auto spinA2 = patch.inverseInertiaA.apply(a2);
    const auto spinB1 = patch.inverseInertiaB.apply(b1);
    const auto spinB2 = patch.inverseInertiaB.apply(b2);
    const T twist = patch.normal.dot(patch.inverseInertiaA.apply(patch.normal) +
                                     patch.inverseInertiaB.apply(patch.normal));

    Symmetric<T> response;
    response.xx = inverseMass + a1.dot(spinA1) + b1.dot(spinB1);
    response.xy = a1.dot(spinA2) + b1.dot(spinB2);
    response.yy = inverseMass + a2.dot(spinA2) + b2.dot(spinB2);
    response.xz = select(canTwist, patch.normal.dot(spinA1 + spinB1), zero);
    response.yz = select(canTwist, patch.normal.dot(spinA2 + spinB2), zero);
    response.zz = select(canTwist, twist, one);
    patch.frictionMass = inverseOf(response);
    patch.frictionMass.zz = select(canTwist, patch.frictionMass.zz, zero);

    const T half = splat<T>(0.5f);
    const T difference = half * (response.xx - response.yy);
    const T mostResponse = half * (response.xx + response.yy) +
                           squareRoot(difference * difference + response.xy * response.xy);
    patch.slidingMass = inversePositive(mostResponse);
    patch.twistMass = select(canTwist, inversePositive(twist), zero);
}

// Масса качения — обратная к сумме обратных инерций тел, кг·м²; вырожденная сумма массы не даёт.
template<class T> void prepareRolling(Patch<T>& patch) {
    const auto& a = patch.inverseInertiaA;
    const auto& b = patch.inverseInertiaB;
    patch.rollingMass =
        inverseOf<T>({a.xx + b.xx, a.xy + b.xy, a.xz + b.xz, a.yy + b.yy, a.yz + b.yz, a.zz + b.zz});
}

// Нормальные массы точек, центр площадки и расстояния до него, затем масса трения (prepareFriction).
// pointCounts — число точек в каждой полосе, maxPointCount — наибольшее из них; в полосах покороче лишние
// точки массы не получают. Нормальная масса точки —
//   1 / (mA⁻¹ + mB⁻¹ + (rA × n)·IA⁻¹(rA × n) + (rB × n)·IB⁻¹(rB × n)).
template<class T> void prepareMasses(Patch<T>& patch, T pointCounts, int maxPointCount) {
    T weights{};
    for (int i = 0; i < maxPointCount; ++i) {
        ConstraintPoint<T>& point = patch.points[i];
        const auto exists = pointCounts > splat<T>(float(i));
        const auto armA = point.armA.cross(patch.normal);
        const auto armB = point.armB.cross(patch.normal);
        const T inverseMass = patch.inverseMassA + patch.inverseMassB + armA.dot(patch.inverseInertiaA.apply(armA)) +
                              armB.dot(patch.inverseInertiaB.apply(armB));
        const T falloff = splat<T>(2) - point.separation / splat<T>(kFullWeightSeparation);
        const T weight = smaller(splat<T>(1), larger(splat<T>(kLeastWeight), falloff));
        const T existingWeight = select(exists, weight, T{});
        weights += existingWeight;
        patch.centerArmA = patch.centerArmA + existingWeight * point.armA;
        patch.centerArmB = patch.centerArmB + existingWeight * point.armB;
        point.normalMass = select(exists, inversePositive(inverseMass), T{});
        // separationsOf прибавляет к зазору проекцию плеч на нормаль, поэтому здесь она вычитается.
        point.separation -= (point.armB - point.armA).dot(patch.normal);
    }

    const T inverseWeight = inversePositive(weights);
    patch.centerArmA = inverseWeight * patch.centerArmA;
    patch.centerArmB = inverseWeight * patch.centerArmB;
    for (int i = 0; i < maxPointCount; ++i) {
        const auto fromCenter = patch.points[i].armA - patch.centerArmA;
        patch.points[i].distanceFromCenter = select(pointCounts > splat<T>(float(i)),
                                                    squareRoot(fromCenter.dot(fromCenter)), T{});
    }
    prepareFriction(patch, pointCounts > splat<T>(1));
}

} // namespace kp
