#pragma once
// Массы площадки на кадр: нормальная масса каждой точки, центр площадки для трения и кручения, масса трения 2 × 2.
// Плечи заданы в осях мира начала кадра и за кадр не поворачиваются, поэтому массы считаются один раз.

#include "ContactConstraint.h"
#include "../lanes/ContactMath.h"

namespace kp::boxstep {

// Масса трения — обратная к 2 × 2 части K = (mA⁻¹ + mB⁻¹) E + Σ (c × t)ᵀ I⁻¹ (c × t) в касательных t1, t2 у центра c;
// масса кручения — 1 / nᵀ (IA⁻¹ + IB⁻¹) n.
template<class T>
void prepareFriction(Patch<T>& patch)
{
    const auto a1 = patch.centerA.cross(patch.t1), a2 = patch.centerA.cross(patch.t2);
    const auto b1 = patch.centerB.cross(patch.t1), b2 = patch.centerB.cross(patch.t2);
    const T xx = patch.invMassA + patch.invMassB + a1.dot(patch.inverseInertiaA.apply(a1)) + b1.dot(patch.inverseInertiaB.apply(b1));
    const T yy = patch.invMassA + patch.invMassB + a2.dot(patch.inverseInertiaA.apply(a2)) + b2.dot(patch.inverseInertiaB.apply(b2));
    const T xy = a1.dot(patch.inverseInertiaA.apply(a2)) + b1.dot(patch.inverseInertiaB.apply(b2));
    const T inverse = inversePositive(xx * yy - xy * xy);
    patch.tanXX = inverse * yy, patch.tanXY = -inverse * xy, patch.tanYY = inverse * xx;
    patch.twistMass = inversePositive(patch.normal.dot(patch.inverseInertiaA.apply(patch.normal) + patch.inverseInertiaB.apply(patch.normal)));
}

// Масса качения — обратная к сумме обратных инерций тел, кг·м²; вырожденная сумма массы не даёт.
template<class T>
void prepareRolling(Patch<T>& patch)
{
    const auto &a = patch.inverseInertiaA, &b = patch.inverseInertiaB;
    const T xx = a.xx + b.xx, xy = a.xy + b.xy, xz = a.xz + b.xz, yy = a.yy + b.yy, yz = a.yz + b.yz, zz = a.zz + b.zz;
    const T cxx = yy * zz - yz * yz, cxy = xz * yz - xy * zz, cxz = xy * yz - xz * yy;
    const T inverse = inversePositive(xx * cxx + xy * cxy + xz * cxz);
    patch.rollingMass = {inverse * cxx, inverse * cxy, inverse * cxz, inverse * (xx * zz - xz * xz), inverse * (xy * xz - xx * yz), inverse * (xx * yy - xy * xy)};
}

// Одна точка каждой из восьми площадок; count — число точек в каждой полосе. Обратная нормальная масса точки (1/кг) —
// mA⁻¹ + mB⁻¹ + Σ (r × n)·I⁻¹(r × n). Центр площадки — среднее точек с весом 1 до зазора 20 мм и до нуля к 40 мм:
// дальние точки ещё не касаются и не должны тянуть центр трения к себе.
template<class T>
void prepareMasses(Patch<T>& patch, T counts, int maxCount)
{
    T weights{};
    for (int i = 0; i < maxCount; ++i) {
        Point<T>& point = patch.points[i];
        const auto live = counts > splat<T>(float(i));
        const auto armA = point.a.cross(patch.normal), armB = point.b.cross(patch.normal);
        const T inverseMass = patch.invMassA + patch.invMassB + armA.dot(patch.inverseInertiaA.apply(armA)) + armB.dot(patch.inverseInertiaB.apply(armB));
        const T weight = smaller(splat<T>(1), larger(splat<T>(1e-10f), splat<T>(2) - point.separation / splat<T>(0.02f)));
        const T liveWeight = choose(live, weight, T{});
        weights += liveWeight;
        patch.centerA = patch.centerA + liveWeight * point.a, patch.centerB = patch.centerB + liveWeight * point.b;
        point.mass = choose(live, inversePositive(inverseMass), T{});
        // Зазор отсчитывается от плеч: gapsOf прибавляет к нему сдвиг тел вдоль нормали.
        point.separation -= (point.b - point.a).dot(patch.normal);
    }
    const T inverseWeight = inversePositive(weights);
    patch.centerA = inverseWeight * patch.centerA, patch.centerB = inverseWeight * patch.centerB;
    for (int i = 0; i < maxCount; ++i) {
        const auto fromCenter = patch.points[i].a - patch.centerA;
        patch.points[i].lever = choose(counts > splat<T>(float(i)), squareRoot(fromCenter.dot(fromCenter)), T{});
    }
    prepareFriction(patch);
}

} // namespace kp::boxstep
