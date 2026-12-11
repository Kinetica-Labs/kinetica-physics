#pragma once
#include "ContactMath.h"

namespace kp::boxstep {
// Нулевая обратная масса соответствует двум неподвижным степеням свободы.
template<class T> inline T inversePositive(T x) {
    const T one = splat<T>(1), zero{};
    const auto valid = x > zero;
    return choose(valid, one / choose(valid, x, one), zero);
}

template<class T> void prepareFriction(Patch<T>& p) {
    const auto a1 = p.centerA.cross(p.t1), a2 = p.centerA.cross(p.t2);
    const auto b1 = p.centerB.cross(p.t1), b2 = p.centerB.cross(p.t2);
    const T xx = p.ma + p.mb + a1.dot(p.ia.apply(a1)) + b1.dot(p.ib.apply(b1));
    const T yy = p.ma + p.mb + a2.dot(p.ia.apply(a2)) + b2.dot(p.ib.apply(b2));
    const T xy = a1.dot(p.ia.apply(a2)) + b1.dot(p.ib.apply(b2));
    const T inverse = inversePositive(xx * yy - xy * xy);
    p.tanXX = inverse * yy, p.tanXY = -inverse * xy, p.tanYY = inverse * xx;
    p.twistMass = inversePositive(p.normal.dot(p.ia.apply(p.normal) + p.ib.apply(p.normal)));
}

// Одна точка каждой из восьми площадок. Пока плечи заданы в осях мира начала шага,
// обратная эффективная масса (1/кг) равна mA⁻¹ + mB⁻¹ + Σ(r×n)·I⁻¹(r×n).
template<class T> void prepareMasses(Patch<T>& p, T counts, int maxCount) {
    T weights{};
    for (int i = 0; i < maxCount; ++i) {
        auto& pt = p.points[i];
        const auto live = counts > splat<T>(float(i));
        const auto ra = pt.a.cross(p.normal), rb = pt.b.cross(p.normal);
        pt.responseA = p.ia.apply(ra), pt.responseB = p.ib.apply(rb);
        const T inverseMass = p.ma + p.mb + ra.dot(pt.responseA) + rb.dot(pt.responseB);
        const T weight = smaller(splat<T>(1), larger(splat<T>(1e-10f), splat<T>(2) - pt.separation / splat<T>(0.02f)));
        const T w = choose(live, weight, T{});
        weights += w;
        p.centerA = p.centerA + w * pt.a, p.centerB = p.centerB + w * pt.b;
        pt.mass = choose(live, inversePositive(inverseMass), T{});
        pt.separation -= (pt.b - pt.a).dot(p.normal);
    }
    const T inv = inversePositive(weights);
    p.centerA = inv * p.centerA, p.centerB = inv * p.centerB;
    for (int i = 0; i < maxCount; ++i) {
        const auto d = p.points[i].a - p.centerA;
        p.points[i].lever = choose(counts > splat<T>(float(i)), squareRoot(d.dot(d)), T{});
    }
    prepareFriction(p);
}
} // namespace kp::boxstep
